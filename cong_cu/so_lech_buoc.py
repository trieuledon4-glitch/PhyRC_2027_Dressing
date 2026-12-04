#!/usr/bin/env python3
"""CHI DE DEBUG (dung GT cua bo cham - KHONG dua vao policy).
So 1 lan chay xo_buoc: diem co the CAMERA (policy dung) <-> diem THAT (GT, result.json: arms_world_m, neck_chain_world_m)
-> lech bao nhieu, lech o dau; dich tung buoc tinh bang camera <-> tinh bang GT; de 2 robot troi bao nhieu so voi nguoi.
Dung: python3 cong_cu/so_lech_buoc.py <log.txt> <result.json> <xo.json>
"""
import sys, re, json, importlib.util, numpy as np

spec = importlib.util.spec_from_file_location('pol', 'participant/policy_ot.py'); P = importlib.util.module_from_spec(spec); spec.loader.exec_module(P)
log, res, cfg = sys.argv[1:4]
L = open(log, errors='ignore').read().splitlines()
R = json.load(open(res)); md = R['metadata']; C = json.load(open(cfg))

# ---- 1. nguoi camera (dong [NGUOI]) -> dat_nguoi nhu policy
m = next(re.search(r'\[NGUOI\] dat dau \(([-+\d.]+),([-+\d.]+)\) huong ([-+\d.]+)', s) for s in L if '[NGUOI] dat dau' in s)
hx, hy, ps = map(float, m.groups()); P.dat_nguoi(hx, hy, ps)
a = np.radians(ps); fw = np.array([np.sin(a), -np.cos(a)]); le = np.array([np.cos(a), np.sin(a)])
B = P.B2_NGUOI
cam = {'vai T': (*B['vai T'], P.TL_VAI_Z), 'vai P': (*B['vai P'], P.TL_VAI_Z), 'khuyu T': (*B['khuyu T'], np.nan), 'khuyu P': (*B['khuyu P'], np.nan),
       'co tay T': (*B['co tay T'], np.nan), 'co tay P': (*B['co tay P'], np.nan), 'ngon T': (*B['ngon T'], P.XT_TAY[2]), 'ngon P': (*B['ngon P'], P.XT_TAY[2])}
A = md['arms_world_m']                          # moi tay: [vai, khuyu, co tay, ban tay] (the gioi)
gt = {}
for ten, k in (('T', 'left'), ('P', 'right')):
    q = np.array(A[k]); gt['vai ' + ten], gt['khuyu ' + ten], gt['co tay ' + ten], gt['ngon ' + ten] = q[0], q[1], q[2], q[3]
# huong nguoi that: tu body_forward_world (mau dau tien co orientation)
bf = None
for line in open(res.replace('result.json', 'samples.jsonl')):
    s = json.loads(line); o = (s.get('geometry_diagnostics') or {}).get('orientation') or {}
    if o.get('body_forward_world'):
        bf = np.array(o['body_forward_world'][:2]); break
print(f'NGUOI camera: dau ({hx:+.3f},{hy:+.3f}) huong {ps:+.1f} do', end='')
if bf is not None:
    psg = np.degrees(np.arctan2(bf[0], -bf[1])); print(f' | huong THAT (body_forward) {psg:+.1f} do -> lech {ps - psg:+.1f} do')
else:
    print()
print('\n== 1. DIEM CO THE: camera (policy dung) vs THAT (GT), lech theo khung nguoi (f = truoc mat, l = sang trai nguoi) ==')
print(f'{"diem":10s} | {"camera x,y,z":22s} | {"THAT x,y,z":22s} | lech f   l   z (cm) | tong xy')
for k in cam:
    c = np.array(cam[k], float); g = np.array(gt[k], float); d = c - g
    print(f'{k:10s} | ({c[0]:+.3f},{c[1]:+.3f},{c[2]:.3f}) | ({g[0]:+.3f},{g[1]:+.3f},{g[2]:.3f}) | '
          f'{100 * d[:2] @ fw:+5.1f} {100 * d[:2] @ le:+5.1f} {100 * d[2]:+5.1f} | {100 * np.hypot(*d[:2]):4.1f}')
nk = np.array(md['neck_chain_world_m']); print(f'co (GT neck giua) ({nk[1][0]:+.3f},{nk[1][1]:+.3f},{nk[1][2]:.3f}) vs dau camera ({hx:+.3f},{hy:+.3f}) -> lech xy {100 * np.hypot(hx - nk[1][0], hy - nk[1][1]):.1f} cm')

# ---- 2. moc dich: M_ (giua 2 ngon, cho R1) va V_ (vai T, cho R0)
Mc = np.array([(cam['ngon T'][0] + cam['ngon P'][0]) / 2, (cam['ngon T'][1] + cam['ngon P'][1]) / 2, P.XT_TAY[2]]); Mg = (gt['ngon T'] + gt['ngon P']) / 2
Vc = np.array(cam['vai T'], float); Vg = gt['vai T']
print('\n== 2. MOC DICH (moi dich buoc = moc + [f, l, dz]) -> lech moc = lech MOI dich cua robot do ==')
for ten, c, g in (('R1: giua 2 ngon (M_)', Mc, Mg), ('R0: vai trai   (V_)', Vc, Vg)):
    d = c - g; print(f'{ten} lech f {100 * d[:2] @ fw:+5.1f}  l {100 * d[:2] @ le:+5.1f}  z {100 * d[2]:+5.1f} cm  (tong {100 * np.linalg.norm(d):.1f} cm)')

# ---- 3. tung buoc: dich camera vs dich GT + con cach (log) + de
def kn(O, v):
    f, l, dz = v; return np.array([O[0] + f * fw[0] + l * le[0], O[1] + f * fw[1] + l * le[1], O[2] + dz])
xong = {}
for s in L:
    mm = re.search(r'\[XO\] t=([\d.]+) XONG BUOC (\d+) .*sau ([\d.]+) s( \(HET GIO\))?: (.*)$', s)
    if mm:
        xong[int(mm.group(2))] = (float(mm.group(1)), bool(mm.group(4)), mm.group(5).strip())
de = []                                            # (t, xy0, xy1, yaw0, yaw1) tu dong [MAC]
for s in L:
    mm = re.search(r'\[MAC\] t=([\d.]+) .*de0 \(([-\d.]+),([-\d.]+)\) de1 \(([-\d.]+),([-\d.]+)\) yaw \(([-\d.]+),([-\d.]+)\)', s)
    if mm:
        v = list(map(float, mm.groups())); de.append((v[0], np.array(v[1:3]), np.array(v[3:5]), v[5], v[6]))
def de_luc(t):
    if not de: return None
    return min(de, key=lambda x: abs(x[0] - t))
NECK = {}                                          # trang thai co ao theo thoi gian (bo cham): nguc/co/dau trong ao, co_ra
for line in open(res.replace('result.json', 'samples.jsonl')):
    try:
        s = json.loads(line); n = s['geometry_diagnostics']['neck']
        NECK[round(s['time_s'], 1)] = ''.join('X' if v else '.' for v in n['chest_neck_head_inside']) + ('+RA' if n['neck_out'] else '')
    except Exception:
        pass
mo_ = re.search(r'cong them ([\d.]+)', '\n'.join(L)); OFF = float(mo_.group(1)) if mo_ else 0.0
def co_luc(t):
    if not NECK: return ''
    return NECK[min(NECK, key=lambda x: abs(x - (t - OFF)))]
print('\n== 3. TUNG BUOC: lech DICH do diem camera (cm, f l z) | robot con cach dich (log) | ao: nguc/co/dau (X = trong ao, +RA = dau ra co ao) | de robot ==')
H = np.array([nk[1][0], nk[1][1]])
de0 = None
for i, b in enumerate(C.get('xo_buoc', []), 1):
    if i not in xong: break
    t, hg, con = xong[i]; s = []
    for r, O_c, O_g in ((0, Vc, Vg), (1, Mc, Mg)):
        if f'r{r}' in b:
            d = kn(O_c, b[f'r{r}']) - kn(O_g, b[f'r{r}'])
            s.append(f'R{r} {100 * d[:2] @ fw:+4.0f}{100 * d[:2] @ le:+4.0f}{100 * d[2]:+4.0f}')
    dd = de_luc(t); sd = ''
    if dd is not None:
        if de0 is None: de0 = dd
        for r in (0, 1):
            p = dd[1 + r] - H; p0 = de0[1 + r] - H
            sd += f' | de R{r} f {p @ fw:+.2f} l {p @ le:+.2f} (troi {100 * np.hypot(*(dd[1 + r] - de0[1 + r])):3.0f} cm)'
    print(f'b{i:2d} {b.get("ten", "")[:34]:34s} | {" ".join(s):30s} | {"HET GIO " if hg else "toi     "}{con[:22]:22s} | ao {co_luc(t):6s}{sd}')
