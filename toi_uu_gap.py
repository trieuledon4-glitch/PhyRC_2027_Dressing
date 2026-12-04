# Toi uu bo tham so GAP AO bang cach cho may tu thu nhieu lan (cach thay huong dan).
# Chay tren VM, trong thu muc ~/PhyRC_2027_Challenge, nen chay trong tmux:
#     python3 toi_uu_gap.py --runs 24
# Moi lan thu: lay mau 1 bo tham so -> chay mo phong chi phan gap (75 giay) -> cham diem -> giu bo tot.
# Ket qua: output/tune/ket_qua.csv (moi lan 1 dong), output/tune/best_checkpoint.json (bo tot nhat).
# Chi dung thu vien co san cua Python (khong can numpy).
import argparse, json, math, os, random, re, shutil, subprocess, time

ROOT = os.path.expanduser("~/PhyRC_2027_Challenge")
TUNE = os.path.join(ROOT, "output", "tune")

# ten: (gia tri bat dau, do lech lay mau ban dau, nho nhat, lon nhat)
PARAMS = {
    "corner_u0":  (148.0,  8.0, 110.0, 190.0),   # cot camera dau ma GOC GAU AO can nam (= cho kep robot_0)
    "corner_u1":  (150.0,  8.0, 110.0, 190.0),   # nhu tren cho robot_1
    "arm_ofs":    (0.0,   0.03, -0.08, 0.08),    # vuon them so voi demo (m)
    "dlift":      (0.21,  0.008, 0.15,  0.27),   # ha them so voi do cao gap demo 0.39 (m)
    "push":       (0.05,  0.015, 0.0,  0.09),    # sat ban, day ngon vao khe gau (m)
    "fine_row":   (155.0, 10.0, 120.0, 190.0),   # hang mep gau tren camera co tay = dung dau ngon
    "find_up":    (0.045, 0.01,  0.03, 0.08),    # do cao tim mep gau (tren do cao gap)
    "drag_back":  (0.0,   0.01,  0.0,  0.06),    # kep xong thu tay ve (m)
    "wy0":        (0.0,   0.06, -0.6,  0.6),     # co tay robot_0 (rad)
    "wp0":        (0.83,  0.08, 0.3,   1.3),
    "wr0":        (0.0,   0.08, -0.5,  0.5),     # robot_0: dang thu xoay nguoc chieu robot_1
    "wy1":        (0.0,   0.06, -0.6,  0.6),     # co tay robot_1: lan 7 & 9 giu duoc ao
    "wp1":        (0.83,  0.08, 0.3,   1.3),
    "wr1":        (0.0,   0.08, -0.5,  0.5),
}
SEEDS = [42, 43, 44, 45, 46, 47]
BATCH, ELITE = 5, 2


def free_gb():
    st = os.statvfs(ROOT)
    return st.f_bavail * st.f_frsize / 1e9


def sample(mean, std, exact=False):
    p = {}
    for k, (v0, s0, lo, hi) in PARAMS.items():
        v = mean[k] if exact else random.gauss(mean[k], std[k])
        p[k] = round(min(hi, max(lo, v)), 4)
    return p


def reward(kq, pickup):
    if kq is None:
        return -5.0
    r = 2 * kq["giu0"] + 2 * kq["giu1"] + 3 * kq["dau0"] + 3 * kq["dau1"]
    r += pickup
    r += min(kq["mieng"] / 2000.0, 2.0)            # mieng gau mo rong (thay mat trong ao)
    r -= 0.02 * max(0.0, kq["t"] - 30.0)             # gap cang nhanh cang tot
    return round(r, 3)


def run_one(k, p, seed, seconds):
    d = os.path.join(TUNE, f"r{k:03d}")
    os.makedirs(d, exist_ok=True)
    q = dict(p, grasp_only=True, snap=True, direct=True, kq_time=seconds - 12)
    json.dump(q, open(os.path.join(d, "checkpoint.json"), "w"), indent=1)
    cmd = ["./run.sh", "python", "/scripts/evaluate_policy.py",
           "--policy", "/project/participant/policy.py",
           "--checkpoint", f"/output/tune/r{k:03d}/checkpoint.json",
           "--seeds", str(seed), "--seconds", str(seconds),
           "--output", f"/output/evaluation/tune_{k:03d}"]
    t0 = time.time()
    # ghi log TRUC TIEP (theo doi duoc trong luc chay): output/tune/dang_chay.txt va rNNN/log.txt
    pat = re.compile(r"\[Teleop\]|native grasp|\[R[01]\]|\[PAIR\]|\[KQ\]|\[KQ_LYDO\]|\[THAM_SO\]|\[ANH\] luu|Pickup|FINAL SCORE|Error|Traceback|loi")
    live = open(os.path.join(TUNE, "dang_chay.txt"), "w")
    live.write(f"=== Lan {k} seed {seed} {json.dumps(p)}\n")
    lf = open(os.path.join(d, "log.txt"), "w")
    lines = []
    proc = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    for ln in proc.stdout:
        lines.append(ln.rstrip("\n"))
        if pat.search(ln):
            lf.write(ln); lf.flush(); live.write(ln); live.flush()
    proc.wait()
    lf.close(); live.close()
    out = "\n".join(lines)
    kq, pickup, imgdir = None, 0.0, None
    for ln in out.splitlines():
        m = re.search(r"\[KQ\] giu0=(\d) giu1=(\d) dau0=(\d) dau1=(\d) lan0=(\d+) lan1=(\d+) t=([\d.]+) mieng=(\d+)", ln)
        if m:
            kq = dict(giu0=int(m[1]), giu1=int(m[2]), dau0=int(m[3]), dau1=int(m[4]),
                      lan0=int(m[5]), lan1=int(m[6]), t=float(m[7]), mieng=int(m[8]))
        m = re.search(r"Pickup ([\d.]+)/5", ln)
        if m:
            pickup = float(m[1])
        m = re.search(r"\[ANH\] luu anh vao (\S+)", ln)
        if m:
            imgdir = m[1].replace("/output", os.path.join(ROOT, "output"), 1)
    shutil.rmtree(os.path.join(ROOT, "output", "evaluation", f"tune_{k:03d}"), ignore_errors=True)
    if imgdir and os.path.isdir(imgdir):          # giu anh cua MOI lan: output/tune/rNNN/anh/
        shutil.move(imgdir, os.path.join(d, "anh"))
        imgdir = os.path.join(d, "anh")
    return kq, pickup, imgdir, (time.time() - t0) / 60.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=24)
    ap.add_argument("--seconds", type=int, default=70)
    ap.add_argument("--min_free_gb", type=float, default=4.0)
    ap.add_argument("--thu", nargs="*", default=None,
                    help="chay DUNG cac bo tham so trong cac file json nay (khong lay mau), vd: --thu a.json b.json")
    ap.add_argument("--seed", type=int, default=None, help="dung 1 seed co dinh cho moi lan")
    a = ap.parse_args()
    os.makedirs(TUNE, exist_ok=True)
    random.seed(int(time.time()))
    mean = {k: v[0] for k, v in PARAMS.items()}
    std = {k: v[1] for k, v in PARAMS.items()}
    pf = os.path.join(TUNE, "phan_phoi.json")
    if os.path.exists(pf):                      # chay tiep tu lan truoc
        z = json.load(open(pf))
        mean.update({k: v for k, v in z["mean"].items() if k in mean})
        std.update({k: v for k, v in z["std"].items() if k in std})
        print("Chay tiep tu phan phoi da luu", flush=True)
    csv = os.path.join(TUNE, "ket_qua.csv")
    if not os.path.exists(csv):
        open(csv, "w").write("lan,seed,diem,giu0,giu1,dau0,dau1,lan_gap0,lan_gap1,t,mieng,pickup,phut," + ",".join(PARAMS) + "\n")
    start = len(open(csv).read().strip().splitlines()) - 1
    best, best_dir, batch = -1e9, None, []
    fixed = []
    for f in (a.thu or []):
        q = dict(mean); q.update(json.load(open(f)))      # 07/11: chep MOI khoa trong json (truoc day bo mat grab_hold, slide_max, keo_ngang0/1...)
        fixed.append((f, q))
    if fixed:
        a.runs = len(fixed)
    for i in range(a.runs):
        k = start + i
        if free_gb() < a.min_free_gb:
            print(f"!! O cung con {free_gb():.1f} GB < {a.min_free_gb} GB -> dung lai cho an toan", flush=True)
            break
        p = fixed[i][1] if fixed else sample(mean, std, exact=(i == 0))
        seed = a.seed if a.seed is not None else SEEDS[k % len(SEEDS)]
        if fixed:
            print(f"--- thu bo tham so trong {fixed[i][0]}", flush=True)
        print(f"=== Lan {k}: seed {seed}, tham so {json.dumps(p)}", flush=True)
        kq, pickup, imgdir, mins = run_one(k, p, seed, a.seconds)
        R = reward(kq, pickup)
        kk = kq or dict(giu0=0, giu1=0, dau0=0, dau1=0, lan0=0, lan1=0, t=0, mieng=0)
        open(csv, "a").write(f"{k},{seed},{R},{kk['giu0']},{kk['giu1']},{kk['dau0']},{kk['dau1']},"
                             f"{kk['lan0']},{kk['lan1']},{kk['t']},{kk['mieng']},{pickup},{mins:.1f},"
                             + ",".join(str(p[x]) for x in PARAMS) + "\n")
        print(f"    -> diem {R}  ({kk})  pickup={pickup}  mat {mins:.0f} phut", flush=True)
        # giu anh cua lan tot nhat, xoa anh cac lan khac cho do day o
        if R > best:
            best = R
            json.dump(dict(p), open(os.path.join(TUNE, "best_checkpoint.json"), "w"), indent=1)
            best_dir = imgdir
            print(f"    ** BO THAM SO TOT NHAT MOI: diem {R} -> output/tune/best_checkpoint.json", flush=True)
        # cap nhat phan phoi lay mau (cross-entropy method)
        batch.append((R, p))
        if len(batch) >= BATCH and not fixed:
            el = sorted(batch, key=lambda z: -z[0])[:ELITE]
            for x in PARAMS:
                vals = [e[1][x] for e in el]
                mean[x] = sum(vals) / len(vals)
                spread = (max(vals) - min(vals)) / 2
                std[x] = max(PARAMS[x][1] * 0.25, 0.6 * std[x] + 0.4 * spread)
            print(f"### Cap nhat sau {len(batch)} lan: tam moi {json.dumps({x: round(mean[x], 3) for x in PARAMS})}", flush=True)
            json.dump(dict(mean=mean, std=std), open(os.path.join(TUNE, "phan_phoi.json"), "w"), indent=1)
            batch = []
    print(f"XONG. Diem tot nhat {best}. Xem output/tune/ket_qua.csv va output/tune/best_checkpoint.json", flush=True)


if __name__ == "__main__":
    main()
