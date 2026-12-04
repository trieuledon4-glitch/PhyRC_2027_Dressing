#!/usr/bin/env python3
"""03/12 – Do hinh TAY NGUOI bang camera + kiem TAY TRONG AO (code cua minh).
CHI dung du lieu duoc phep: depth/rgb camera tong quan + camera dau, base_pose_world.

Khung H = khung camera tong quan (camera gan theo nguoi): x ngang nguoi, nguoi nhin ve -y, z len, met.
1) do_tay(): diem cloud tong quan (H) -> moi tay: ban tay, huong tay, do dai, song tay (z cao nhat theo tung lat).
2) uoc_H(): vi tri khung H trong the gioi, tu COT 2 robot thay trong camera tong quan + base_pose_world.
3) nhan_tay(): chieu cac diem doc song tay vao 2 camera DAU -> PHU (vai) / HO (da) / CHE (vat khac o truoc) / KHONG THAY.
"""
import numpy as np

# ---------- camera tong quan (gan theo nguoi; thong so cong khai trong contract) ----------
def _look_at(eye, tgt, up):
    eye, tgt, up = (np.asarray(a, float) for a in (eye, tgt, up))
    z = tgt - eye; z /= np.linalg.norm(z)
    x = np.cross(z, up); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.stack([x, y, z], 1), eye          # cot = truc quang hoc (x phai, y xuong, z truoc)


OV_R, OV_T = _look_at([0.0, 2.8, 2.25], [0.0, 0.45, 1.0], [0, 0, 1])
OV_F = 128 / np.tan(np.radians(30))

# ---------- camera dau (giong policy_ot.py) ----------
CAM_DAU_R = np.array([[0.0, -0.5736, 0.8192], [-1.0, 0.0, 0.0], [0.0, -0.8192, -0.5736]])
CAM_DAU_T = np.array([0.0856, 0.0, 1.5621])
CAM_DAU_F = 182.80294486
COT_XY = np.array([-0.093, -0.098])            # cot (mast_link) trong khung de, tu stretch_4.usd


def yaw_q(q):
    w, x, y, z = q
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def cloud_tong_quan(dep, ok, rgb):
    v, u = np.mgrid[0:dep.shape[0], 0:dep.shape[1]]
    m = ok & (dep > 0.05)
    d = dep[m]
    P = np.stack([(u[m] + 0.5 - 128) / OV_F * d, (v[m] + 0.5 - 128) / OV_F * d, d], -1) @ OV_R.T + OV_T
    return P, rgb[m].astype(np.int16)


def la_vai(c):        # xanh duong hoac vang (vien)
    r, g, b = c[..., 0], c[..., 1], c[..., 2]
    return ((b > 120) & (b > r + 50) & (b > g + 30)) | ((r > 150) & (g > 130) & (b < 100))


def la_xam(c, tol=22):
    r, g, b = c[..., 0], c[..., 1], c[..., 2]
    return (np.abs(r - g) < tol) & (np.abs(g - b) < tol) & (r > 90)


# ---------- 1) do tay ----------
def do_tay(P, lat=0.03):
    """P: diem cloud khung H. Tra dict 'T' (x>0) / 'P' (x<0)."""
    nguoi = P[(np.abs(P[:, 0]) < 0.45) & (P[:, 1] > -0.6) & (P[:, 1] < 0.9) & (P[:, 2] > 0.3) & (P[:, 2] < 1.7)]
    out = {}
    for ten, dau in (("T", 1), ("P", -1)):
        a = nguoi[(dau * nguoi[:, 0] > 0.10) & (dau * nguoi[:, 0] < 0.35) & (nguoi[:, 2] > 0.8)]
        if len(a) < 30:
            out[ten] = None
            continue
        y0 = np.percentile(a[:, 1], 1)                          # ban tay = phia truoc nhat (-y)
        # song tay: theo tung lat y, lay diem cao nhat
        ys = np.arange(y0, a[:, 1].max(), lat)
        S = []
        for y in ys:
            s = a[(a[:, 1] >= y) & (a[:, 1] < y + lat)]
            if len(s) >= 3:
                k = s[:, 2].argmax()
                S.append([np.median(s[:, 0]), y + lat / 2, s[k, 2]])
        S = np.array(S)
        # huong tay (mat ngang) = duong thang qua song tay
        c = S[:, :2].mean(0); U, _, Vt = np.linalg.svd(S[:, :2] - c); d = Vt[0]
        if d[1] < 0:
            d = -d                                                 # tu ban tay ve phia vai (+y)
        s_ = (S[:, :2] - S[0, :2]) @ d
        out[ten] = dict(tay=S[0].copy(), huong=d, dai=float(s_.max()), song_s=s_, song_z=S[:, 2], song=S,
                        ngang=float(np.percentile(np.abs((a[:, :2] - S[0, :2]) @ np.array([-d[1], d[0]])), 90)))
    return out


def diem_doc_tay(t, buoc=0.02, truoc=0.04, lech=(-0.025, 0.0, 0.025)):
    """Diem tren song tay (khung H): s tu -truoc (truoc ban tay) toi het tay; moi s 3 diem ngang. Tra (s, P (n,3,3))."""
    s = np.arange(-truoc, t["dai"] + 1e-6, buoc)
    n_ = np.array([-t["huong"][1], t["huong"][0]])
    xy = t["tay"][:2] + s[:, None] * t["huong"]
    z = np.interp(s, t["song_s"], t["song_z"])
    P = np.stack([np.concatenate([xy + l * n_, z[:, None]], 1) for l in lech], 1)
    return s, P


# ---------- 2) khung H trong the gioi tu cot robot ----------
def cot_the_gioi(bp):
    a = yaw_q(bp[3:7]); c, s = np.cos(a), np.sin(a)
    return np.array([bp[0] + c * COT_XY[0] - s * COT_XY[1], bp[1] + s * COT_XY[0] + c * COT_XY[1]])


def uoc_H(P, C, BP, tam=(0.0, 0.25)):
    """Tim 2 cot robot (xam, cao 0.8-1.45 m, xa nguoi) trong cloud H, khop voi cot the gioi -> (x, y, yaw) cua H, sai so m."""
    m = (P[:, 2] > 0.8) & (P[:, 2] < 1.45) & la_xam(C) & (np.hypot(P[:, 0] - tam[0], P[:, 1] - tam[1]) > 0.5)
    Q = P[m, :2]
    if len(Q) < 40:
        return None
    # gom cum bang o 5 cm + lien thong
    k = np.floor(Q / 0.05).astype(int); key = {tuple(x) for x in k}
    nhan = {}; cum = 0
    for x in key:
        if x in nhan:
            continue
        st = [x]; nhan[x] = cum
        while st:
            a = st.pop()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    b = (a[0] + dx, a[1] + dy)
                    if b in key and b not in nhan:
                        nhan[b] = cum; st.append(b)
        cum += 1
    lab = np.array([nhan[tuple(x)] for x in k])
    to = sorted(((np.sum(lab == i), i) for i in range(cum)), reverse=True)
    to = [i for n, i in to if n >= 20][:2]
    if len(to) < 2:
        return None
    A = [np.median(Q[lab == i], 0) for i in to]
    W = [cot_the_gioi(BP[r]) for r in (0, 1)]
    best = None
    for perm in ((0, 1), (1, 0)):
        a = np.array([A[perm[0]], A[perm[1]]]); w = np.array(W)
        ca, cw = a.mean(0), w.mean(0)
        th = np.arctan2(*(w[1] - w[0])[::-1]) - np.arctan2(*(a[1] - a[0])[::-1])
        R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]]); t = cw - R @ ca
        err = float(np.abs(np.linalg.norm(a[1] - a[0]) - np.linalg.norm(w[1] - w[0])))
        if best is None or err < best[3]:
            best = (t[0], t[1], th, err)
    return best


def H_sang_the_gioi(H, P):
    c, s = np.cos(H[2]), np.sin(H[2])
    P = np.asarray(P, float)
    return np.stack([H[0] + c * P[..., 0] - s * P[..., 1], H[1] + s * P[..., 0] + c * P[..., 1], P[..., 2]], -1)


# ---------- 3) nhan diem tren tay bang camera dau ----------
KHONG, CHE, TREN, HO, PHU = 0, 1, 2, 3, 4      # thu tu tin cay tang dan
TEN_NHAN = ("khong thay", "bi che", "vai phia tren", "ho", "phu")


def nhan_diem(W, rgb, dep, ok, bp, tol=0.05):
    """W (N,3) the gioi -> nhan moi diem theo 1 camera dau."""
    a = yaw_q(bp[3:7]); c, s = np.cos(a), np.sin(a)
    d = W - np.asarray(bp[:3])
    pb = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], -1)
    Pc = (pb - CAM_DAU_T) @ CAM_DAU_R                # = R^T (pb - T)
    z = Pc[:, 2]
    u = np.floor(Pc[:, 0] / np.maximum(z, 1e-6) * CAM_DAU_F + 128).astype(int)
    v = np.floor(Pc[:, 1] / np.maximum(z, 1e-6) * CAM_DAU_F + 128).astype(int)
    out = np.full(len(W), KHONG)
    vao = (z > 0.05) & (u >= 0) & (u < 256) & (v >= 0) & (v < 256)
    if not vao.any():
        return out
    dd = dep[v[vao], u[vao]].astype(float); hl = ok[v[vao], u[vao]] & (dd > 0.05)
    vai = la_vai(rgb[v[vao], u[vao]].astype(np.int16))
    dung = hl & (np.abs(dd - z[vao]) < tol)
    truoc = hl & (dd <= z[vao] - tol)
    L = np.full(vao.sum(), KHONG)
    L[dung & vai] = PHU; L[dung & ~vai] = HO; L[truoc & vai] = TREN; L[truoc & ~vai] = CHE
    out[vao] = L
    return out


def nhan_tay(t, H, cams):
    """cams = [(rgb, dep, ok, bp), ...] 2 camera dau. Tra s (n,), nhan (n,) tot nhat giua cac camera va 3 diem ngang."""
    s, P = diem_doc_tay(t)
    W = H_sang_the_gioi(H, P.reshape(-1, 3))
    L = np.stack([nhan_diem(W, *c) for c in cams]).max(0).reshape(len(s), -1)
    return s, L.max(1)


def tom_tat(s, L, dai):
    """Ti le phu tren phan THAY DUOC (phu / (phu + ho)) va so diem thay; doan dau tay (s < 0.15) rieng."""
    thay = (L == PHU) | (L == HO)
    ph = float((L == PHU)[thay].mean()) if thay.any() else np.nan
    dau = (s >= -0.02) & (s < 0.15) & thay
    ph_dau = float((L[dau] == PHU).mean()) if dau.any() else np.nan
    return dict(phu=ph, n_thay=int(thay.sum()), phu_dau=ph_dau, n_dau=int(dau.sum()), ho=int((L == HO).sum()))


# ---------- 3b) nhan diem bang camera TONG QUAN (gan theo nguoi -> khong can doi khung) ----------
def nhan_diem_ov(P, rgb, dep, ok, tol=0.05):
    Pc = (np.asarray(P, float) - OV_T) @ OV_R
    z = Pc[:, 2]
    u = np.floor(Pc[:, 0] / np.maximum(z, 1e-6) * OV_F + 128 - 0.5).astype(int)
    v = np.floor(Pc[:, 1] / np.maximum(z, 1e-6) * OV_F + 128 - 0.5).astype(int)
    out = np.full(len(P), KHONG)
    vao = (z > 0.05) & (u >= 0) & (u < 256) & (v >= 0) & (v < 256)
    dd = dep[v[vao], u[vao]].astype(float); hl = ok[v[vao], u[vao]] & (dd > 0.05)
    vai = la_vai(rgb[v[vao], u[vao]].astype(np.int16))
    dung = hl & (np.abs(dd - z[vao]) < tol); truoc = hl & (dd <= z[vao] - tol)
    L = np.full(vao.sum(), KHONG)
    L[dung & vai] = PHU; L[dung & ~vai] = HO; L[truoc & vai] = TREN; L[truoc & ~vai] = CHE
    out[vao] = L
    return out


def nhan_tay_ov(t, rgb, dep, ok):
    s, P = diem_doc_tay(t)
    L = nhan_diem_ov(P.reshape(-1, 3), rgb, dep, ok).reshape(len(s), -1)
    return s, L.max(1)
