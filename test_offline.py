# KIEM TRA OFFLINE (khong can Isaac Sim, chay ~2 giay):
#     python3 test_offline.py participant/policy.py c1.json
# Chay bo may trang thai GAP cua policy (FIND -> LOWER -> PUSH -> READY -> CLOSE -> WAIT -> LIFT -> CHECK)
# tren 1 mo hinh vat ly DON GIAN (khong phai Isaac): tay/lift co toc do, mat ban, chong vai o mep gau,
# dau ngon cham ban/cham mep chong vai thi BI CHAN (than robot bi day lui - dung nhu log r024/r026).
# Muc dich: bat loi LOGIC (sai trang thai, sai dau, dung qua som...) truoc khi ton 30 phut chay sim.
# KHONG chung minh duoc vat ly that (vai mem, gap 1 lop) -> van phai chay sim de xac nhan.
import importlib.util, io, json, sys, contextlib
import numpy as np

TABLE = 0.57
STACK = 0.012      # chong 2 lop vai + dem va cham (code BTC: 2 lop cach nhau < 1.1 cm, dem 5 mm)
DT = 0.05


def load(policy_path, cfg_path):
    spec = importlib.util.spec_from_file_location("pol", policy_path)
    P = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(P)
    with contextlib.redirect_stdout(io.StringIO()):
        P.apply_params(cfg_path)
    P.SNAP = False
    return P


def run(P, r, hem0=0.03, verbose=False):
    """hem0 > 0: mep gau o TRUOC dau ngon hem0 m luc bat dau FIND; < 0: ngon dang o tren than ao."""
    A = P.Arm(r)
    lt, Rt, wy, wp, wr = A.recipe()
    c = 0.179 - 0.312 * wp                  # dau ngon cao hon lift bao nhieu (khop log: wp0 0.394->0.573, wp0.25 0.472->0.573)
    lift, arm, base, fing = TABLE + 0.05 - c, 0.30, 0.0, 0.40
    hem_x = (arm - base) + hem0
    jp = np.zeros(13)
    A.go("FIND", 0.0)
    trace, prev, why = [], None, []
    out = io.StringIO()
    held = False
    for k in range(1800):
        t = k * DT
        tip = arm - base
        over = tip > hem_x + 0.005
        floor = TABLE + (STACK if over else 0.0)
        ftz = max(lift + c, floor)
        A.ftz, A.ftx, A.fty = ftz, 0.5 + tip, 0.0
        A.dt = 0.19
        A.dn = (0.19 + (hem_x - tip)) if not over else 0.14
        A.ug = 1500 if over else 0
        A.dz = (500, A.dn, A.dn)
        A.dk = (20, -1.0, -1.0)
        A.tilt = 0.0
        jp[3], jp[4:8], jp[8:11], jp[11] = lift, arm / 4, [wy, wp, wr], fing
        bp = np.array([0.0, base, 0.0, 1.0, 0.0, 0.0, 0.0])
        cloth = 3000 if held else (1500 if over else 300)
        a = np.zeros((2, 9))
        with contextlib.redirect_stdout(out):
            A.step(t, jp, bp, 0, 0.0, 0.0, cloth, 0, True, False, a)
        if A.s != prev:
            trace.append(f"{t:5.1f}s {A.s:6s} arm={arm:.3f} ngon_z={ftz:.3f} mep_truoc_ngon={hem_x - tip:+.3f} than_lui={base:.3f}")
            prev = A.s
        # ---- vat ly gia lap ----
        dl = float(a[r, 3]) * 0.05
        lift = max(lift + dl, floor - c)
        da = float(np.clip(a[r, 4], -1, 1)) * 0.03
        if da > 0:
            on_table = ftz < TABLE + 0.006
            hits_edge = (not over) and (tip + da > hem_x) and ftz < TABLE + STACK + 0.004
            if on_table or hits_edge:
                base += da                   # ngon bi chan -> tay duoi ra = than lui (dung nhu log)
                if not why or why[-1] != ("ban" if on_table else "mep"):
                    why.append("ban" if on_table else "mep")
        arm += da
        if a[r, 8] > 0:
            held = over and (tip - hem_x) > 0.01 and ftz <= TABLE + STACK + 0.008
            fing = 0.15 if held else 0.10
        elif a[r, 8] < 0:
            fing, held = 0.40, False
        if A.s in ("HOLD", "RESET") and k > 20:
            break
    log = [l for l in out.getvalue().splitlines() if any(x in l for x in ("xong (truot", "MEP GAU DA TOI", "CHECK vai", "NGON DUNG TRUOC"))]
    return A.s, trace, log, why


def main():
    pol, cfgs = sys.argv[1], sys.argv[2:]
    for cfg in cfgs:
        P = load(pol, cfg)
        print(f"===== {cfg}: {json.load(open(cfg))}")
        for r in (0, 1):
            for hem0, ten in ((0.03, "ngon dung TRUOC mep 3 cm"), (-0.04, "ngon dang TREN than ao 4 cm")):
                s, trace, log, why = run(P, r, hem0)
                ok = "CAM DUOC" if s == "HOLD" else "HONG"
                print(f"--- R{r}, {ten}: KET QUA {ok} (trang thai cuoi {s})  bi chan boi: {why or 'khong'}")
                for l in trace:
                    print("    " + l)
                for l in log:
                    print("    | " + l.strip())


if __name__ == "__main__":
    main()
