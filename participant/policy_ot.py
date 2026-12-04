# PhyRC 2027 - policy: 2 robot cung gap 2 ben GAU AO, xoay ao, dua toi 2 tay nguoi nom va keo ao vao
# Chi dung obs duoc phep: rgb 5 camera, joint_position, base_pose_world cua chinh robot, simulation_time_s.
# Khong doc vi tri ao / nguoi tu mo phong, khong chay lai quy dao demo.
import os, time, zlib, struct
import numpy as np

# ============================== ANH DEBUG ==============================
SNAP = True                     # dat False truoc khi nop bai
SNAP_DIR = "/output/anh"
VID_FPS = 4.0                   # quay "video" 5 camera (anh PNG 4 khung/giay) khi SNAP=True; 0 = tat
SNAP_EVERY = 10.0

# ============================== GAP AO ==============================
# Do tu anh camera dau trong 3 demo luc gap (tam vung xanh cua ao):
#   robot_0 thay ao o cot ~115, hang ~177 ; robot_1 thay ao o cot ~178, hang ~182
HEAD_T = ((125, 177), (178, 182))   # r0 125 (truoc 115): anh 22h28 kep robot_0 (ben phai) lech ra ngoai ~4 cm
LIFT_T = 0.54
# cong thuc gap rieng tung robot, lay tu dung lan gap cua robot do trong demo:
# (lift, R, wrist_yaw, wrist_pitch, wrist_roll) ; tay vuon = R + y_robot
LOW = (0.39, 0.94, 0.01, -0.03, -0.04)   # demo1 robot_0 luc gap: tay ha sat ban, co tay thang
RECIPES = (
    [LOW,
     (0.537, 0.94, -0.327,  0.287,  2.761),   # demo2 robot_0
     (0.536, 0.88,  0.001,  0.010, -0.835),   # demo3 robot_0
     (0.536, 0.93, -0.275,  0.283,  0.300)],
    [LOW,
     (0.536, 0.99, -0.275,  0.283,  0.368),   # demo2 robot_1
     (0.460, 0.89,  0.001, -0.266,  0.220),   # demo1 robot_1
     (0.600, 0.98,  0.000,  0.020,  1.940)],  # demo3 robot_1
)
# camera co tay: 2 dau ngon kep nam quanh hang 155, cot 55 va 200 -> o cua so nay phai thay GAU (vang)
TIP_WIN = (138, 178, 45, 212)   # hang tu..den, cot tu..den: dai ngay duoi 2 dau ngon (anh sm19: dau ngon o hang ~140)
KEP_LOST = 0.106                # dang giu ma ngon khep het muc nay = tuot ao
LIFT_UP, HOLD_S = 0.12, 3.5
DI_DEU, DI_DEU_TRE = False, 0.05   # 03/12 json "di_deu", "di_deu_tre": 2 kep XO di cung tien do, kep nhanh CHO kep cham (tre >= m)
KHOA_DE_TUYET = False          # 03/12 json "khoa_de_tuyet": khoa de mem tinh de can dung TUYET DOI tu dich kep (sua dao dong)
KHOA_NGANG_MAX = -1.0          # 03/12 json "khoa_ngang_max": >=0 -> phan bu de theo NGANG nguoi chi toi da bay nhieu m (doc van KHOA_DE_MEM); lech ngang -> xoay than (ngam)
KHOA_DE_MEM = 0.0              # 03/12 json "khoa_de_mem": >0 = cho de khoa doi toi da bay nhieu m de kep toi dung dich (0 = khoa cung nhu cu)
GHI_CAM_CO_TAY = False         # 02/12 json "ghi_cam_co_tay": CHI KHI PHAT TRIEN - ghi rgb+depth camera co tay moi buoc XO (can luu_moc + snap)
CHECK_DAU_MIN = 0              # 03/12 json "check_dau_min": >0 = CHECK con dem vai CAMERA DAU trong 4 cm quanh dau ngon (sau nang); >= nay cung la cam duoc
CHECK_VAI_MIN = 800            # 02/12: CHECK sau nang: diem vai camera co tay >= nay = cam duoc (cu 1500: 7/94 lan gap THAT bi tha nham, seed 312 tu 0 -> 0 diem)
GRAB_HOLD = 4.0                # WAIT: phai dung yen >= 4 s moi nang (env chi dinh ao vao kep sau GRAB_SETTLE_FRAMES=60 khung kep dung yen)
DRAG_BACK = 0.0                 # gap xong thu tay ve 3 cm luc nang
HOVER_LIFT = 0.55               # do cao an toan khi vuon tay tren ban (sm19-21 vuon o 0.537 khong va ban)
FIND_UP = 0.05                  # DIRECT: do cao tim gau = do cao gap + 5 cm (khong cham vai)
CORNER_U = [148.0, 150.0]       # cot tren camera dau ma kep cua robot nam (anh 14h29) -> dua goc gau ao ve day
FIND_MAX = 0.32                 # rut tay toi da 18 cm khi tim gau
SLIDE_IN, SLIDE_V, SLIDE_MAX = 0.03, 0.001, 0.15
KEO_N = [0.0, 0.0]             # quang keo ngang RIENG tung robot (c7: R1 keo 5.2 cm thi vuot qua goc gau ra mep suon ao)
KEO_NGANG, KEO_V = 0.0, 0.10    # >0: (cach cua thay) ngon da khieu vao khe gau -> moi tay keo RA NGOAI KEO_NGANG m (toi 2 goc gau) roi moi kep
SEQ_PUSH, SEQ_MAX = False, 20.0  # True: R1 dung cho (ngon duoi sat ban) toi khi R0 luon khe + keo ngang xong moi day; cho toi da SEQ_MAX s
KEP_EP = 0.0                   # 07/11 e5: >0: do mo ngon jp[11] < KEP_EP khi ha/day = MAT BAN EP NGON lam kep dong (R0 0.50->0.16) -> coi la cham, nang tay
FIND_XA = 9.0                  # 07/11: >0 nho: FIND thay mep gau con XA hon SLIDE_GAP + FIND_XA thi VUON TOI TU TU (dung voi arm_ofs am: REACH dung truoc gau, khong vuon qua ao)
REACH_V, SLIDE_T, NAV_TOL = 0.5, 20.0, 8.0   # 07/11: toc do vuon REACH (m/s), thoi gian day toi da (s), sai so canh goc gau NAV (px)
GIU_THAN = 0.0                 # >0: khi day vao khe, banh xe day than TOI bu phan bi lui (lenh = GIU_THAN * than_lui) -> ngon co luc chen vao
DRESS_STEPS = 0                # >0: chi lam N buoc dau cua KF (vd 2 = RA_CHO_TRONG + NANG_LEN) roi DUNG YEN GIU AO (khong tha)
SLIDE_LUI = 0.03                # SLIDE: than bi day lui qua muc nay (m) thi dung day
SLIDE_H = 0.004                 # SLIDE: dau ngon cach mat ban 4 mm khi truot (khong ep xuong ban)
SLIDE_GAP, D_TIP = 0.02, 0.20       # SLIDE: mep gau phai nam truoc dau ngon >= 2 cm; D_TIP = do sau dau ngon neu khong do duoc
FIND_FWD = 0.25                 # khi KHONG thay gau: vuon them toi da 25 cm (ban dau chi rut ve)
ARM_OFS = 0.0                   # vuon them so voi demo (m)
TABLE_Z = 0.57                  # chi la gia tri DU PHONG: moi lan thay ao se DO LAI bang camera dau (Policy.do_ban)
FT_CLEAR = 0.006                # dung ha khi dau ngon cach mat ban 6 mm (fingertip_position_base)
DLIFT = 0.21                    # ha them so voi do cao gap cua demo 0.39 (m); am = thap hon
TILT_HARD = 4.0                 # che do DIRECT: de nghieng them qua 4 do thi dung ha (an toan)
DOWN_V = 0.02                   # ha kep 2 cm/s cho toi khi cham vai/mat ban
CONTACT_UP = -0.02              # cham ban roi nang len bao nhieu truoc khi dong kep
GRASP_ONLY = False              # True khi toi uu tham so: chi gap + giu, khong mac ao
KQ_TIME = 75.0                  # che do toi uu: qua thoi diem nay thi in ket qua du chua gap xong
SCAN_V, SCAN_L, SCAN_R, FWD0, SEE_N = 0.8, 5.0, 5.0, 0.4, 1000
R1_OFFSET_X = 0.47              # demo: robot_1 dung ben +x robot_0 ~0.47 m luc gap
CACH_R1 = 0.38                  # R0 khong lai gan R1 hon (m, theo x) khi R1 dang di theo R0 (chong dam nhau)
READY_WAIT = 15.0
PAIR_WAIT = 120.0
RATE = dict(lift=1.54, arm=1.21)

# ============================== MAC AO ==============================
# Nguoi nom ngoi o khoang x=PX, quay mat ve -y, 2 tay gio ve phia truoc (-y).
# Cac diem dung duoi day do doi tu thiet ke (doi xung quanh nguoi), tham khao cach lai trong demo.
PX = 0.03                       # nguoi nom ngoi o x ~ PX, y ~ 0.45, quay mat ve -y, 2 tay gio ve -y
C_GRIP = 0.45                   # kep nam truoc tam de robot (arm + C_GRIP) m theo huong mat robot
                                # (kiem tra: voi so nay, goc xoay than tinh ra -104/-76 do, demo1 do duoc -96..-109 / -72..-81)
STAGE = (PX, -0.38)             # cho trong de xoay ao
# Moi buoc:
#  ("pair", cx, cy, goc_xoay_do, lift0, lift1, arm0, arm1, gio): 2 de robot cach nhau dung bang luc gap (S0),
#        than quay thang -y; goc 0 = robot_0 ben -x, 180 = 2 robot da doi cho (ao da xoay 180 do)
#  ("side", y_de, x_de, lift0, lift1, arm0, arm1, gio): 2 de robot dung 2 ben nguoi (PX +- x_de),
#        than xoay vao trong sao cho 2 kep van cach nhau S0 (khong keo cang ao)
KF = [
    ("RA_CHO_TRONG", "pair", STAGE[0], STAGE[1],   0, 0.46, 0.46, 0.02, 0.02, 40),
    ("NANG_LEN",     "pair", STAGE[0], STAGE[1],   0, 0.70, 0.70, 0.02, 0.02, 10),   # ao lo lung, khong cham san
    ("XOAY_1",      "pair", STAGE[0], STAGE[1],  22, 0.70, 0.70, 0.02, 0.02, 10),
    ("XOAY_2",      "pair", STAGE[0], STAGE[1],  45, 0.70, 0.70, 0.02, 0.02, 10),
    ("XOAY_3",      "pair", STAGE[0], STAGE[1],  67, 0.70, 0.70, 0.02, 0.02, 10),
    ("XOAY_4",      "pair", STAGE[0], STAGE[1],  90, 0.70, 0.70, 0.02, 0.02, 10),
    ("XOAY_5",      "pair", STAGE[0], STAGE[1], 112, 0.70, 0.70, 0.02, 0.02, 10),
    ("XOAY_6",      "pair", STAGE[0], STAGE[1], 135, 0.70, 0.70, 0.02, 0.02, 10),
    ("XOAY_7",      "pair", STAGE[0], STAGE[1], 157, 0.70, 0.70, 0.02, 0.02, 10),
    ("XOAY_XONG",   "pair", STAGE[0], STAGE[1], 180, 0.70, 0.70, 0.02, 0.02, 10),
    ("RA_TRUOC",     "side", -0.20, 0.45, 0.61, 0.69, 0.52, 0.52, 20),   # dung 2 ben, mieng ao truoc 2 tay
    ("CANH_NGUOI",   "side",  0.42, 0.45, 0.61, 0.69, 0.52, 0.52, 20),
    ("NANG_CAO",     "side",  0.45, 0.45, 0.84, 0.84, 0.52, 0.52, 12),
    ("XO_TAY_1",     "side",  0.46, 0.43, 0.70, 0.84, 0.26, 0.30, 12),   # thu tay: mieng ao truot vao 2 tay
    ("XO_TAY_2",     "side",  0.46, 0.43, 0.77, 0.84, 0.06, 0.22, 12),
    ("QUA_DAU",      "side",  0.72, 0.42, 0.77, 0.84, 0.02, 0.03, 15),   # di ra sau: ao qua dau
    ("SAU_LUNG",     "side",  1.05, 0.31, 0.80, 0.82, 0.15, 0.20, 15),
    ("KEO_XUONG_1",  "side",  1.05, 0.31, 0.85, 0.50, 0.30, 0.25, 10),   # keo ao xuong lung
    ("KEO_XUONG_2",  "side",  1.05, 0.31, 0.95, 0.40, 0.40, 0.23, 8),
]

# ============================== GIAI DOAN (09/11) ==============================
# Chi la LOP DANH DAU tren may trang thai co san (khong doi hanh vi), de sau nay sua tung giai doan rieng:
#   GAP      : mode SCAN / GRASP / SOLO   = tim ao + toan bo cac state gap (NAV ... HOLD)  -> tag gd1_gap_ok
#   MANG     : KF RA_CHO_TRONG .. XOAY_XONG = nhac ao khoi ban, mang ra cho trong, xoay ao 180 do
#   CHUAN_BI : KF RA_TRUOC .. NANG_CAO      = dua ao toi truoc / canh nguoi, nang cao - DUNG TRUOC KHI CHAM NGUOI
#   MAC      : KF XO_TAY_1 .. KEO_XUONG_2   = xo tay, qua dau, sau lung, keo xuong (phan mac ao that)
#   XONG     : mode RELEASE / DONE          = tha ao
# (mode GIU cua dress_steps: giu nguyen giai doan dang lam do)
GIAI_DOAN = ("GAP", "MANG", "CHUAN_BI", "MAC", "XONG")
KF_TEN = [k[0] for k in KF]
KF_I_CHUAN_BI = KF_TEN.index("RA_TRUOC")    # buoc KF dau tien cua CHUAN_BI
KF_I_MAC = KF_TEN.index("XO_TAY_1")         # buoc KF dau tien cua MAC
# Goc co tay (yaw, pitch, roll) tung buoc. Diem mau chot ma ban truoc thieu: luc thu tay xo ao, demo1 cup co tay
# robot_0 xuong (pitch ~ -0.83) va xoay co tay robot_1 (yaw ~ +0.83) de quay mieng ao ve phia 2 ban tay nguoi.
W_GIU = ((0.00, 0.01, 0.56), (0.00, -0.27, 0.00))      # luc mang ao di (demo1 t=44..77)
WRIST = {
    "XO_TAY_1":    ((0.00, -0.83, 0.55), (0.83, -0.27, 0.00)),
    "XO_TAY_2":    ((0.00, -0.82, 0.55), (0.83, -0.27, 0.00)),
    "QUA_DAU":     ((0.27, -0.53, 0.55), (0.30, -0.24, 0.00)),
    "SAU_LUNG":    ((0.40, -0.25, 0.55), (-0.04, -0.13, 0.02)),
    "KEO_XUONG_1": ((-0.07, -0.07, 0.56), (-0.10, -1.13, 0.04)),
    "KEO_XUONG_2": ((-0.07, -0.05, 0.56), (-0.10, -1.13, 0.04)),
}
POS_TOL, LIFT_TOL, ARM_TOL, WR_TOL = 0.07, 0.04, 0.05, 0.08

# ============================== MANG MOI (10/11, theo demo7) ==============================
# Ban cu (KF XOAY_1..XOAY_XONG): 2 de di vong doi cho nhung THAN KHOA o -90 do -> duong noi 2 kep quay 180 do
# con moi kep giu nguyen huong -> moi dau ao bi van nua vong, mat mieng ao (log gd0_mac_cu 74-83 s).
# Ban moi = QUAY CUNG ca khoi (2 robot + ao) quanh tam de R1: R1 chi xoay than tai cho, R0 di vong quanh R1,
# goc than R0 quay CUNG goc voi R1 -> khoang cach + huong 2 kep so voi ao khong doi. Co tay giu nguyen goc luc gap.
#   NHAC  : nang lift MANG_LIFT, rut tay tu tu ve MANG_ARM (de dung yen)
#   LUI   : ca khoi lui MANG_LUI m nguoc huong tay (ra khoi ban)
#   XOAY  : quay ca khoi 180 do quanh de R1, chieu quay sao cho R0 di vong phia KHONG co ao/ban
#   VE_LAN: ca khoi di toi y = MANG_LAN_Y (lan giua ban va nguoi), giu nguyen goc
#   DI_TOI: ca khoi di toi tam (PX, MANG_Y) truoc mat nguoi, giu nguyen goc
MANG_MOI = False            # json "mang_moi": true -> dung MANG moi thay cho KF RA_CHO_TRONG..XOAY_XONG
DUNG_SAU_MANG = False       # json "dung_sau_mang": true -> xong MANG thi dung yen giu ao (chua CHUAN_BI / MAC)
MANG_LIFT, MANG_ARM, MANG_ARM_V = 0.70, 0.06, 0.05
MANG_LUI, MANG_W, MANG_V = 0.35, 0.20, 0.20
MANG_LAN_Y, MANG_Y = -0.60, -0.65
# 16/11 TRANH (json "mang_tranh": m, vd 2.0): XOAY (thuan kim dong ho) + LAT quet ve phia +x ~1.3 m. Neu sau LUI khoi o ben TRAI
# nguoi (x < x dau, uoc luong camera) ma cach < mang_tranh -> them buoc TRANH: tinh tien ca khoi toi x = x dau - mang_tranh (giu y)
# roi moi XOAY/LAT (seed 4 ban 1: R0 ket o dau goi, ao cham nguoi som). None = tat.
MANG_TRANH = None
MANG_BUOC = (("NHAC", 15), ("LUI", 12), ("XOAY", 45), ("VE_LAN", 12), ("DI_TOI", 45))
# LAT_KEP (10/11): sau XOAY, robot dang dung PHIA NGOAI ao (ao giua robot va nguoi). De giong demo (2 robot dung 2 ben nguoi,
# tay chia ve -y, ao o truoc nguoi) moi robot phai TU DI VONG quanh CHINH KEP CUA NO: kep dung yen, de di vong phia ngoai
# (R0 phia +x, R1 phia -x), than quay ~ +163 / -162 do. Lan luot: R0 truoc, R1 dung giu. Xong thi ca cap TINH TIEN (khong quay):
#   VE_LAN (y de = y luc gap + LAT_LAN_DY, truoc ban) -> DI_NGANG (x = PX) -> DI_TOI (y de = y luc gap + LAT_DICH_DY, 2 ben nguoi, ao chua cham nguoi)
LAT_KEP = False             # json "lat_kep": true
LAT_YAW = [-106.0, -71.0]   # goc than cuoi (do) R0 / R1 - nhu demo7 luc ao cham nguoi
LAT_LIFT, LAT_W = 0.85, 0.20
LAT_LAN_DY, LAT_DICH_DY = 0.26, 0.51   # lan / dich = y trung binh 2 de LUC GAP (base_pose_world) + DY (khong co y co dinh trong phong)
LAT_CANH_BAO = 0.03         # kep lech qua muc nay (m) -> in CANH BAO
MANG_BUOC_LAT = (("NHAC", 15), ("LUI", 12), ("XOAY", 45), ("LAT0", 40), ("LAT1", 40),
                 ("VE_LAN", 20), ("DI_NGANG", 45), ("DI_TOI", 20))
# MO_KHE (10/11): ngay sau LAT1, 2 de DUNG YEN; nang lift ca 2 len KHE_LIFT, roi xoay co tay 2 robot CUNG LUC, cung luong,
# moi nac KHE_NAC do toi KHE_MAX do, thu 3 cach: chi pitch, chi roll, ca hai. Moi nac in [KHE] (xanh_dam 2 co tay = thay long ao).
# Xong chon goc co min(xanh_dam R0, R1) lon nhat, giu goc do (w_mang) cho cac buoc sau.
MO_KHE = False              # json "mo_khe": true -> chen buoc MO_KHE sau LAT1
KHE_DICH = None             # json "khe_dich": [[yaw,pitch,roll] R0, [..] R1] goc TUYET DOI cho cach "dich" (vd demo7: R0 (0,0.30,1.36), R1 (0,-0.25,-1.13))
KHE_SAU = "LAT1"            # json "khe_sau": buoc dung truoc MO_KHE ("LAT1" = canh ban; "DI_TOI" = da toi 2 ben nguoi)
# DIEM LUU (chi khi phat trien, xem chay_tu_moc.sh): json "luu_moc": true -> policy dat self.moc_can = ten moc,
# chay_moc.py thay thi luu trang thai mo phong + bien policy. evaluate_policy.py (bai nop) bo qua thuoc tinh nay.
LUU_MOC = False
# MO KHE RONG (10/11 toi): sau khi van kep xong (GIU), 2 de nhich lai gan nhau DEU 2 BEN cho 2 kep cach nhau KHE_KEP m
# (None = giu nguyen) -> gau chung xuong, 2 lop tach ra. Do khe camera dau KHE_DO_T s (trung binh 2 s cuoi) roi luu moc_mo_khe_xong.
KHE_KEP = None              # json "khe_kep": vd 0.42
KHE_DO_T = 8.0              # json "khe_do_t": s tu luc bat dau GIU toi luc chot so do
# XO TAY (11/11, giai doan MAC doan dau): sau GIU do khe -> mode XO_TAY: NANG (2 kep cao hon tay XT_CAO) -> TIEN (ca cap tinh tien,
# KHONG quay, giua 2 kep toi tren tay) -> HA (lift ha XT_V m/s, XT_HA m) -> giu XT_GIU s -> luu moc_xo_tay_xong.
# TAM THOI: vi tri tay nguoi XT_TAY lay tu metadata danh gia (arms_world_m, seed 42) - CHI de thu; sau nay thay bang camera.
XO_TAY = False              # json "xo_tay"
XT_TAY = (0.1119, -0.021, 1.142)  # 28/11 LUAT: giua 2 dau ngon tu CAMERA | json "xt_tay": [x, y, z] giua 2 dau ban tay nguoi (the gioi)
XT_LECH = (0.0, 0.0)        # json "xt_lech": [dx, dy] lech dich giua 2 kep so voi XT_TAY
XT_CAO = 0.10               # json "xt_cao": giua 2 kep cao hon tay bao nhieu luc NANG
XT_V = 0.02                 # json "xt_v": toc do ha lift (m/s)
XT_HA = 0.25                # json "xt_ha": ha tong cong bao nhieu (m)
XT_V_DE = 0.05              # json "xt_v_de": toc do tinh tien de (m/s)
XT_GIU = 4.0                # json "xt_giu": s dung yen sau khi ha xong
XT_LIFT_MAX = 1.15          # json "xt_lift_max" (demo7 R0 len 1.13)
XT_XOAY = 28.0              # json "xt_xoay": do, quay CUNG ca khoi quanh giua 2 kep TRUOC khi tien (+ = nguoc chieu kim dong ho, nhin tu tren)
XT_W = 0.10                 # rad/s toc do quay ca khoi
# 14/11: json "xt_xoay_tu_dong": true -> goc XOAY TINH TU 2 KEP THAT (dau ngon): quay sao cho duong noi kep R0 -> R1 song song duong noi
# ban tay TRAI -> PHAI nguoi (huong XT_YAW_NGUOI + 180 do); xoay xong do lai, con lech > xt_xoay_tol do thi xoay bu (toi da xt_xoay_lan lan).
# json "xt_giu_arm": true -> suot XO_TAY giu arm 2 robot o gia tri luc bat dau (seed 42/43: ao keo arm R1 0.06 -> 0.16-0.20 lam lech goc 2 kep).
XT_XOAY_TU_DONG, XT_XOAY_TOL, XT_XOAY_LAN, XT_GIU_ARM = False, 3.0, 2, False
# 14/11: json "xt_r1_dat": true -> sau XOAY_BU, truoc TIEN: DE R1 di toi dich (KEP R1 DUNG YEN: moi buoc tinh lai goc than + arm tu dau ngon do that,
# co tay yaw R1 bu nguoc goc than -> ao khong xoan). Dich = vi tri de R1 demo7 luc ao cham nguoi (143.7 s), THEO DAU NGUOI: truoc xt_r1_de[0],
# trai xt_r1_de[1] (demo7: +0.24, -0.52), tru doan TIEN con lai. KIEM truoc TIEN: goc 2 kep/2 ban tay < 5 do, tam lech ngang < 3 cm,
# de R1 (sau TIEN) cach tay phai nguoi >= xt_r1_cach_min -> khong dat thi DUNG (khong tien).
XT_R1_DAT, XT_R1_DE, XT_R1_V, XT_R1_CACH_MIN = False, (0.24, -0.52), 0.05, 0.15
# DEN NGUOI (11/11 theo video demo7): 2 de dung NGANG 2 BEN nguoi, ao ngay TRUOC 2 ban tay (camera dau thay tay nguoi).
# json "xt_duong": true -> sau NANG di theo: LUI (giua 2 kep ra xa tay XT_XA theo huong mat nguoi) -> XOAY XT_XOAY
#   -> NGANG (giua 2 kep thang truoc tay) -> TIEN (giua 2 kep cach dau ngon XT_TRUOC) -> (HA neu xt_ha > 0) -> giu -> luu XT_MOC.
XT_DUONG = False            # json "xt_duong"
XT_YAW_NGUOI = 0.0          # json "xt_yaw_nguoi": do, nguoi quay bao nhieu (0 = mat nhin -y). TAM THOI ghi cung (seed 42: 21.5)
XT_XA = 0.65                # json "xt_xa": giua 2 kep cach dau ngon (m) luc di ngang
XT_TRUOC = 0.12             # json "xt_truoc": giua 2 kep cach dau ngon (m) luc dung cuoi
XT_KEP = None               # json "xt_kep": dat lai khoang cach 2 kep (m) luc NANG (None = giu)
XT_MOC = "moc_xo_tay_xong"  # json "xt_moc": ten moc luu khi xong
# MAC BUOC 2 (11/11, json "b2": true, chay tu moc_den_nguoi): DE DUNG YEN (khong tinh tien), chi lift + arm (+ xoay than tai cho de giu
# khoang cach 2 kep): B2_NANG (lift +b2_nang) -> B2_RUT (2 kep cung lui ve phia nguoi b2_rut m theo huong mat nguoi, b2_v m/s;
# arm huong RA XA nguoi nen phai RUT arm) -> B2_HA (lift -b2_ha) -> giu b2_giu s -> anh B2_XONG.
B2 = False
B2_NANG, B2_RUT, B2_V, B2_HA, B2_GIU, B2_ARM_MIN = 0.0, 0.22, 0.02, 0.0, 4.0, 0.005
B2_DE = 0.0                 # json "b2_de": sau RUT, 2 de lui them ve phia nguoi (m)
B2_RUT_TOI = None           # json "b2_rut_toi" (m, 14/11): B2_RUT DUNG khi tam 2 kep con cach DAU NGON (XT_TAY) bay nhieu theo huong mat nguoi
                            # (seed 42 dat: +0.065 sau RUT -> -0.01 sau DE; seed 43 rut co dinh 19 cm -> -0.10, kep R0 ti len tay trai)
B2_HA_KEP_Z = 0.0           # json "b2_ha_kep_z" (>0, 14/11): B2_HA ha TUNG robot toi khi KEP (dau ngon) o do cao nay (seed 42 dat: 1.021/1.047),
                            # thay vi ha lift co dinh b2_ha (seed 43: cung ha 15 cm lift ma kep R0 cao hon 13 cm -> vai trum len tay)
B2_DMIN = 0.10              # json "b2_dmin": dung de neu tam de cach diem nguoi (B2_NGUOI) < muc nay
# 14/11 (goi y cua thay): json "b2_chuan": true -> THAY B2_RUT + B2_DE bang B2_CHUAN: 2 de + goc than + arm DI THANG TOI "TU THE CHUAN"
# tinh THEO NGUOI (dau + huong mat, tu uoc_luong_nguoi/dat_nguoi). Tu the chuan = lan seed 42 dat 50/50 sau RUT + DE (moc_lui_de),
# do bang cong_cu/bang_tu_the.py: moi robot (truoc, trai) cua DE so voi dau nguoi (m), goc than - huong mat (do), arm (m).
# (Seed 43 cu: B2 rut/lui QUANG CO DINH tu cho dung khac seed 42 vai cm -> kep R0 lech 14 cm, tay trai TREN 2 lop.)
B2_CHUAN = False
B2_CHUAN_TT = ((0.149, 0.473, -112.1, 0.005), (0.103, -0.326, -73.5, 0.003))   # json "b2_chuan_tt"
B2_CHUAN_W = 0.10           # rad/s toc do quay than toi da khi di toi tu the chuan
# 14/11: json "b2_go": true -> trong B2_HA phat hien KEP BI CHAN (lift ha ma dau ngon do that - fingertip_position_base - khong xuong theo:
# (lift da ha) - (dau ngon da ha) > b2_chan). Seed 43: lift ha 14 cm ma kep R0 chi xuong ~10 cm (ti len BAN TAY TRAI, cach 4 cm) -> lop duoi
# khong chui duoi tay, khe trai dep 0.7 cm, tay TREN 2 lop. Seed 42 kep xuong NHIEU hon lift (khong bi chan).
# Bi chan -> B2_GO: nang lai lift luc bat dau ha -> dich KEP robot do ra xa ban tay (diem tay uoc luong B2_NGUOI) cho cach >= b2_cach
# (it nhat 2 cm) -> ha lai. Toi da b2_thu_max lan.
B2_GO, B2_CHAN, B2_CACH, B2_THU_MAX = False, 0.03, 0.07, 2
B2_NANG2 = 0.0              # json "b2_nang2": sau RUT/DE nang lift tu tu (XT_V) them (m)
XO_VAO_KET = "b5"           # json "xo_vao_ket": "dung" -> xong xo_vao thi DUNG (khong sang B5 cu)
XO_VAO = []                 # json "xo_vao": 30/11 DUA TAY VAO AO theo nguoi lai (lai4 10-30 s), THAY B2/B4/B6 (cung dang buoc nhu xo_buoc)
B2_NANG2_R = [0.0, 0.0]     # json "b2_nang2_r": [R0, R1] nang THEM rieng tung kep o B2_NANG2 (m)
B2_MOC = "moc_tay_vao_khe"  # json "b2_moc" ("" = khong luu)
B2_MOC_DE = ""              # json "b2_moc_de": luu moc ngay sau khi de lui xong (vd "moc_lui_de"), "" = khong
# MAC BUOC 3 (11/11, json "b3": true, chay tu moc_tay_vao_khe; theo demo7 pha 4): 2 de CUNG tien ve phia nguoi (-huong mat nguoi)
# b3_tien m, DONG THOI nang lift b3_nang m (ti le theo quang di, b3_v m/s), arm + goc than + co tay giu nguyen; dung neu de < B2_DMIN toi nguoi.
B3 = False
B3_TIEN, B3_NANG, B3_V, B3_GIU = 0.10, 0.10, 0.02, 4.0
B3_MOC = "moc_xo_tay_xong"  # json "b3_moc" ("" = khong luu)
# MAC BUOC 4 (11/11, json "b4": true, chay tu moc_tay_vao_khe): dua ao DOC CANG TAY ve phia vai: 2 de cung tien (-huong mat nguoi)
# b4_tien m, lift doi b4_dz m moi 1 m tien (cang tay seed 42 doc XUONG ~ -0.51), b4_v m/s; arm/goc than/co tay giu nguyen;
# moi b4_buoc m luu 1 moc "moc_b4_<cm>" de kiem bang cong_cu/kiem_tay_khe.py (CHI KHI PHAT TRIEN). Dung neu de < B2_DMIN toi nguoi.
B4 = False
B4_TIEN, B4_DZ, B4_V, B4_BUOC, B4_GIU = 0.30, -0.51, 0.02, 0.05, 3.0
# MAC BUOC 5 (11/11, json "b5": true, chay tu moc_b4_XX; theo demo7 151-162 s): R1 THA kep, lui ra NGOAI (-ngang nguoi) b5_r1_lui m;
# R0 MOT MINH tien doc nguoi (-huong mat nguoi) b5_tien m, lift tang dan toi b5_lift (1.13); roi HA NHANH lift toi b5_ha_z (0.34),
# giu b5_giu s. Moi b4_buoc m luu moc "moc_b5_<cm>" (kiem tay bang cong_cu). Dung R0 neu de < B2_DMIN (json b2_dmin) toi nguoi.
B5 = False
GIU_ARM = False             # json "giu_arm": true -> B4/B5 giu arm chu dong (11/11: lenh 0 thi ao keo arm duoi 0.07 -> 0.35-0.52 m)
B5_R1_LUI, B5_TIEN, B5_LIFT, B5_HA_Z, B5_V, B5_GIU, B5_CHO = 0.45, 0.50, 1.13, 0.34, 0.03, 4.0, 2.0
# 12/11 giu arm CHAC: lenh arm = clip(arm_gain * sai / RATE, +-arm_clip) (cu: 3.0 / 0.3 -> ao van keo arm 0.07 -> 0.35).
# arm_lech > 0: trong B4_DI / B5_DI neu arm lech > arm_lech/2 so voi luc bat dau -> DE DUNG TIEN (cho arm ve) -> arm lech <= arm_lech.
ARM_GAIN, ARM_CLIP, ARM_LECH = 3.0, 0.3, 0.0
# 12/11: dung tien khi lech > 0.75*arm_lech, tien lai khi < 0.6*arm_lech; dung qua arm_cho_max s (arm khong ve duoc) -> KET THUC buoc di.
ARM_CHO_MAX = 5.0
# b4_moc_buoc > 0: B4 chi luu MOC DAY DU moi b4_moc_buoc m; cac buoc b4_buoc con lai chi luu VI TRI HAT AO (nhanh, de kiem tay).
B4_MOC_BUOC = 0.0
# MAC BUOC 6 (12/11, json "b6": true, sau B4_DUNG): moi robot di theo HUONG CANH TAY TREN tay ben minh (khuyu -> vai):
# de tien theo huong ngang khuyu->vai, lift doi theo DUNG do doc cua canh tay tren; truoc khi di nang tai cho b6_nang_truoc m.
# Dung khi arm lech > b6_arm_max so voi luc bat dau B4, de < B2_DMIN toi nguoi, hoac runner (kiem tay) yeu cau.
# B6_TAY: TAM THOI seed 42 (arms_world_m, CHI KHI PHAT TRIEN) - sau nay thay bang camera. R0 = tay TRAI (+x), R1 = tay PHAI.
B6 = False
B6_TIEN, B6_V, B6_NANG_TRUOC, B6_ARM_MAX, B6_GIU = 0.40, 0.02, 0.0, 0.03, 3.0
B6_NT, B6_NT_MAX, B6_NT_V = False, 1.20, 0.03   # json "b6_nang_thang": (voi b6_tiep) 2 robot DUNG YEN, nang lift b6_nt_v m/s toi b6_nt_max (dung than ao)
B6_TIEP, B6_TEN = False, "moc_b6"   # json "b6_tiep": nap moc B6_ (vd moc_gan_vai) -> B6 DI TIEP tu cho dang dung (s ve 0); "b6_ten": tien to ten moc
B6_MOC = ""                 # json "b6_moc": luu moc DAY DU khi B6 di xong (vd "moc_gan_vai"), "" = khong
# B5 (12/11): json "b5_huong": "dau" -> R0 tien tu kep R0 ve phia DAU nguoi (B2_NGUOI['co'], TAM THOI seed 42) roi qua them b5_qua m
# (thay vi doc nguoi); "b5_moc": luu moc day du khi B5 xong.
B5_HUONG, B5_QUA, B5_MOC = "doc", 0.10, ""
# B5 theo LO CO (12/11, json "b5_co": true; CHI KHI PHAT TRIEN - runner chay_moc.py do lo co ao bang hat ao, dat self.co_do / self.co_dung):
# R0 di theo huong dua TAM LO CO ve DINH DAU (cap nhat moi lan kiem ~3 cm), lift tang b5_nang_doc m moi 1 m di (toi da b5_lift);
# CHI HA NHANH khi lo co TREN dau (lech ngang < 8 cm va cao hon dinh dau). Ao khong theo robot / het b5_tien / gan nguoi -> DUNG, KHONG ha.
B5_CO, B5_NANG_DOC = False, 1.0
# B5 R1 DAY (12/11, json "b5_day": true; theo demo7 157-160 s): sau khi R1 tha + lui, R1 di toi TRUOC MAT nguoi (vi tri/huong de nhu demo7
# luc 158.0 s, TINH THEO DAU NGUOI: truoc b5_r1_rel[0] m, trai b5_r1_rel[1] m, yaw than = huong mat nguoi + b5_r1_rel[2] do), lift b5_r1_lift,
# co tay b5_r1_w, kep MO; roi DUOI arm b5_r1_duoi m trong b5_r1_duoi_t s (day than truoc ao qua tren dau), GIU yen; roi R0 lam B5 nhu cu.
# B5_DAU: dau nguoi seed 42 (khop dau neck_chain, TAM THOI - sau thay camera).
B5_DAY, B5_R1_REL, B5_R1_LIFT, B5_R1_W, B5_R1_DUOI, B5_R1_DUOI_T = False, (1.078, -0.391, 151.6), 0.92, (0.0, -0.26, -1.13), 0.40, 1.5
B5_DAU = (-0.0855, 0.4935)   # 28/11 LUAT: dau = vi tri nguoi camera seed 42
# 15/11: R1 di VONG theo KHUNG NGUOI (json "b5_r1_vong": trai, vd -0.62): diem trung gian (truoc b5_r1_rel[0], trai b5_r1_vong) roi moi vao dich.
# Duong cu (giu x the gioi, di theo y) cat qua goc ghe/dau goi khi nguoi xoay (seed 43 -29 do) -> R1 ket 60 s. None = duong cu.
# b5_r1_wp_t: o 1 diem trung gian qua so giay nay (bi chan) -> bo qua, sang diem sau.
B5_R1_VONG, B5_R1_WP_T = None, 20.0
# 12/11 (CHI KHI PHAT TRIEN - can runner do lo co): json "b5_cho_co": true -> R0 CHI HA NHANH khi lo co ao TREN dau (runner dat self.co_do['tren']);
# di xong ma chua tren dau -> dung giu, do lo co moi 1 s toi b5_cho_co_t s; van chua / ao khong theo robot (co_dung) -> KHONG ha (B5_DUNG).
# "b5_r1_lift2" > 0: trong luc R0 di, R1 (da day, arm duoi) nang lift len gia tri nay de giu than truoc ao tren cao.
B5_CHO_CO, B5_CHO_CO_T, B5_R1_LIFT2 = False, 8.0, 0.0
# 12/11 cach (d): json "b5_r1_them" > 0 -> trong luc R0 di (va luc cho lo co), R1 DUOI arm THEM b5_r1_them m CUNG TOC DO voi R0 (B5_V),
# day than truoc ao tu truoc mat qua dinh dau ra sau. Arm R1 toi b5_r1_arm_max thi DE R1 TIEN theo huong than (yaw) phan con lai;
# de R1 dung neu tam de < b5_r1_dmin toi diem nguoi (B2_NGUOI).
B5_R1_THEM, B5_R1_ARM_MAX, B5_R1_DMIN = 0.0, 0.50, 0.20
# 12/11 HA KIEU DEMO7: json "b5_sat": true -> R0 di xong thi dua KEP R0 toi canh dau (theo dau nguoi: truoc b5_sat_rel[0], ve phia R0 dang dung
# |b5_sat_rel[1]| m; demo7 161.7 s: sau dau 7 cm, canh 14 cm) roi moi HA NHANH (lift -1). "b5_r1_rut": true -> R1 RUT arm ve b5_r1_rut_v (0.02)
# NGAY khi R0 bat dau ha (than truoc ao truot qua dau). Trong luc ha: moi 0.1 s yeu cau runner do lo co (hat_can moc_b5_ha_XX), in lift/kep moi 0.1 s.
B5_SAT, B5_SAT_REL, B5_R1_RUT, B5_R1_RUT_V = False, (-0.073, 0.136), False, 0.02
# duong vong (12/11): 1) nang kep cao hon dinh dau b5_sat_tren (lift toi da b5_sat_lift_max; khong du -> van vong ngang) 2) ngang toi canh
# 3) lui ra sau 4) lift ve b5_lift 5) ha. Moi buoc: kep0 cach DAU (doan khop dau -> dinh dau uoc luong) < b5_sat_dmin -> DUNG, KHONG HA.
B5_SAT_TREN, B5_SAT_LIFT_MAX, B5_SAT_DMIN = 0.10, 1.30, 0.08
# 12/11 DUA KEP RA SAU LUNG (json "b5_vong": true): R0 di xong -> luu moc b5_vong_moc ("moc_truoc_vong") -> R1 theo b5_vong_r1
# ("rut": rut arm ve b5_r1_rut_v TRUOC roi R0 moi di; "ha": ha lift R1 b5_vong_r1_ha m trong luc R0 di; "giu": giu nguyen)
# -> R0 NGANG sang phai toi trai b5_vong_dich[1] -> R0 LUI toi truoc b5_vong_dich[0] (theo dau nguoi) -> CHI HA khi kep cach dich < b5_vong_tol.
# b5_vong_dan: de dan truoc kep bao nhieu m (0.05; lon hon = de keo manh hon), b5_vong_t: thoi gian toi da moi buoc.
# Dung, KHONG ha neu kep GAN dau hon luc bat dau va < b5_sat_dmin. B5_VAI_P: vai phai seed 42 (TAM THOI) de bao kep sau vai bao nhieu.
B5_VONG, B5_VONG_MOC, B5_VONG_R1, B5_VONG_R1_HA = False, "", "giu", 0.10
B5_VONG_DICH, B5_VONG_TOL, B5_VONG_DAN, B5_VONG_T = (-0.183, -0.150), 0.03, 0.05, 12.0
B5_VAI_P = (-0.2059, 0.3865, 0.878)   # 28/11 LUAT: camera
# 12/11 DUONG DI KIEU DEMO7 (json "b5_demo": true, chay tu moc_r1_day): R0 KHONG di ngang qua sau gay. Kep R0 o BEN TRAI dau:
# 1) DM_TRUOC: dua kep toi (truoc b5_dm_truoc[0], trai b5_dm_truoc[1]) so voi dau, lift b5_dm_lift[0] (demo7 155-160 s: +0.18, +0.21, 0.99)
# 2) DM_LUI: di TU TRUOC RA SAU ngay ben trai dau toi b5_dm_sau (demo7 161.7 s: -0.06, +0.18) trong b5_dm_t s, lift -> b5_dm_lift[1] (1.13)
# 3) HA NHANH het toc do xuong b5_ha_z. Do lo co moi 0.25 s (di) / 0.1 s (ha). Dung, KHONG ha neu kep gan dau hon luc bat dau va < b5_sat_dmin.
B5_DEMO, B5_DM_TRUOC, B5_DM_SAU, B5_DM_LIFT, B5_DM_T, B5_DM_VMAX = False, (0.18, 0.21), (-0.06, 0.18), (0.99, 1.13), 1.2, 0.6
# 12/11 QUA DINH DAU (json "b5_qd": true; anh demo7 161.5-161.7 s: kep R0 o NGAY TREN dinh dau, ao vat qua dau): 1) QD_NANG lift toi da
# (b5_qd_lift), thieu thi ngoc co tay pitch; 2) QD_TRUOC kep toi (truoc b5_qd_truoc[0], trai b5_qd_truoc[1]); 3) QD_QUA di qua dinh dau toi
# b5_qd_sau, CHI di khi kep cao hon dinh dau >= b5_qd_tren (neu kep gan dau theo ngang < 0.15 m); 4) chi HA khi kep sau dinh dau >= b5_qd_sau_min.
B5_QD, B5_QD_TRUOC, B5_QD_SAU, B5_QD_TREN, B5_QD_SAU_MIN, B5_QD_LIFT, B5_QD_PITCH_MAX = False, (0.18, 0.08), (-0.12, 0.08), 0.08, 0.10, 1.30, 0.8
# 12/11 (lan 2): de MANH (dich chay theo thoi gian b5_qd_t s + day theo van toc, gioi han b5_qd_vmax); R1 rut arm ve b5_qd_r1_arm khi bat dau QUA;
# QUA qua b5_qd_ha_t s ma kep chua sau dinh dau -> VAN HA (khong mat diem ong tay).
B5_QD_T, B5_QD_VMAX, B5_QD_R1_ARM, B5_QD_HA_T = 1.5, 0.6, -1.0, 1e9
# 15/11: QUA dieu khien EM (json "b5_qd_qua_vmax", "b5_qd_qua_k"): seed 43 vmax 0.6 + he so 3 -> de R0 dao dong +-8 cm chu ky 2 s
# khi kep cham dau -> khong tien -> KET. None = dung b5_qd_vmax va he so 3 (nhu cu).
B5_QD_QUA_VMAX, B5_QD_QUA_K = None, 3.0
B5_QD_QUA_MIN_T = 0.0       # QUA DAU: it nhat bao nhieu s moi duoc xong (de ao kip theo kep qua dau; 0 = nhu cu)
B5_QD_KET_HA = None           # json "b5_qd_ket_ha": KET ma kep da qua dinh dau (truoc <= gia tri nay, m) -> van HA. None = dung yen nhu cu
# 12/11 R1 KEP CO AO (json "b5_ck": true, CHI KHI PHAT TRIEN: runner do lo co + bao kep dinh ao): A) R1 dua kep toi diem VANH LO CO gan nhat,
# dong kep, cho dinh (runner r_dinh); B) R1 nang lift toi b5_ck_lift, roi mang co ao QUA DAU toi (truoc b5_ck_sau) so voi dau; C) R1 ha b5_ck_ha m + mo kep,
# R0 ha nhanh. Dung, khong ha neu kep R1 khong dinh sau b5_ck_thu lan thu.
B5_CK, B5_CK_LIFT, B5_CK_SAU, B5_CK_HA, B5_CK_THU = False, 1.15, -0.10, 0.30, 3
# 21/11 KEO ONG TAY (json "b5_ot": true; CO MA SAT ong tay khong tu truot vao tay luc QD): sau R1 DAY XONG, truoc QD, R1 lan luot
# voi tung tay trong "ot_tay": [{"kep": [x,y,z] diem vanh cua tay ao de kep, "tip": dau ngon, "el": khuyu}] -> nang + rut arm, toi tren diem kep,
# ha, DONG KEP, keo vanh ra truoc dau ngon (ot_a[0]) duoi truc tay ot_v_duoi, roi DOC TAY toi ot_a[1] (qua co tay -> ban tay thoi ra), mo kep, lui.
# Toc do: di tu do ot_v_di, keo ot_v_keo m/s. (THU KHA THI: diem kep/tay lay tu do dac moc; ban nop se thay bang camera.)
B5_OT, OT_TAY, OT_A, OT_V_DUOI, OT_NANG, OT_V_DI, OT_V_KEO, OT_ARM_RUT = False, [], (-0.08, 0.20), -0.05, 0.10, 0.08, 0.03, 0.05
# 23/11 THEO TELEOP CO MA SAT (vuong5090, 50/50): json "b5_tl": true. Sau R1 DAY XONG (truoc QD): R1 rut arm, ra GIUA TRUOC MAT nguoi,
# arm chi thang vao nguoi, roi R1 (kep MO) DAY NHIEU NHIP giua 2 cang tay o do cao ban tay + quet sang tay phai + ha thap day len;
# R0 chung ao roi nang ra sau vai trai. Toa do khung nguoi: f = theo huong mat nguoi (fw_), l = sang trai nguoi (ng_), dz.
# R1: so voi giua 2 dau ngon tay (B2_NGUOI ngon T/P, z XT_TAY). R0: so voi vai trai (B2_NGUOI vai T, z TL_VAI_Z). Moc thoi gian = giay sau khi R1 vao cho.
B5_TL, TL_K, TL_DE1, TL_HUONG1, TL_VAI_Z, TL_LIFT_DI = False, 1.0, (0.74, 0.17), (-0.96, -0.29), 0.878, 0.82
TL_SAU, TL_DZ = 1.0, 0.0     # json "tl_sau": nhan do sau DAY (f am) cua R1; "tl_dz": cong do cao kep R1 (m)
# 23/11 DOAN KET theo teleop 58-84 s (json "tl_ket": true): KHONG qua dinh dau. R0 (giu gau sau vai trai) HA DAN xuong 0.03 keo gau doc lung;
# R1 day vao nguc, KEP vat truoc (tau TL_R1_KEP) roi keo xuong -> co ao tuot qua dau (teleop: co 83.5 s, mat truoc 84 s). Xong -> B5_DUNG.
TL_KET = False
TL_R1_KET = [(23.0, -0.31, -0.14, -0.10), (24.0, -0.31, -0.14, -0.10), (25.0, -0.47, -0.18, -0.02), (29.0, -0.35, -0.03, 0.09),
             (33.0, -0.44, -0.15, 0.03), (35.0, -0.42, -0.10, -0.02), (37.0, -0.40, -0.05, -0.15), (41.0, -0.40, -0.03, -0.09),
             (45.0, -0.41, -0.03, -0.19), (47.0, -0.41, -0.03, -0.19)]
TL_R0_KET = [(22.0, (-0.19, 0.01, 0.09)), (23.0, (-0.24, 0.0, -0.04)), (25.0, (-0.14, 0.0, -0.16)), (29.0, (-0.12, 0.0, -0.35)),
             (33.0, (-0.12, 0.01, -0.44)), (41.0, (-0.11, 0.06, -0.44)), (45.0, (-0.09, 0.03, -0.47)), (47.0, (-0.09, 0.03, -0.47))]
TL_R1_KEP = 35.0
# 24/11 XO ONG TAY THEO QUY TAC (json "b5_xo": true; nguon goc: docs/nguon_goc_moc.md): sau khi R1 vao cho (nhu B5_TL), chay lan luot
# cac buoc trong XO_BUOC. Moi buoc: muc tieu R1 (f,l,dz so giua 2 dau ngon), R0 (f,l,dz so vai trai) HOAC R0 dich tuong doi (df,dl,dz so vi tri
# R0 luc bat dau buoc), toc do v (m/s), giu (s) sau khi toi, tmax (s). Xong buoc khi CA 2 kep toi muc tieu (< XO_TOL) roi giu; qua tmax -> sang buoc sau.
B5_XO, XO_TOL, XO_KET = False, 0.03, "qd"     # xo_ket: "qd" = sau do R0 qua dinh dau (B5_DI), "tl" = doan ket keo xuong 2 phia, "dung" = dung yen
XO_BUOC = []
XO_SAU = []   # 25/11 json "xo_sau": cac buoc XO chay SAU khi QD (qua dau) + ha xong (doan ket doi xung)
TL_ANH = (10.5, 26.0, 50.0)   # json "tl_anh": tau chup anh camera (sau nhip tay trai, sau nhip tay phai, cuoi doan ket)
TL_DE_MIN = 0.0   # json "tl_de_min": de R1 khong tien gan hon muc nay (m, theo huong mat nguoi, tinh tu giua 2 dau ngon; teleop gan nhat 0.40)
TL_ARM_MAX = 0.50   # json "tl_arm_max": arm vuot muc nay thi DE tien bu phan con lai (teleop: de R1 tien 17 cm luc day)
TL_W1, TL_W1_YAW = None, None   # json "tl_w1": [yaw,pitch,roll] co tay R1 khi DAY (teleop -0.3,-0.1,-1.1); "tl_w1_yaw": [[tau, yaw],...] doi yaw theo moc
TL_R1 = [(0.0, 0.17, 0.13, -0.11), (1.5, 0.17, 0.13, -0.11), (3.0, -0.14, -0.01, -0.03), (5.0, -0.33, -0.07, -0.03), (7.0, -0.31, -0.21, -0.03),
         (10.0, -0.28, -0.13, -0.03), (12.5, -0.12, -0.07, -0.03), (14.0, -0.27, -0.12, -0.03), (15.0, -0.21, -0.10, -0.03),
         (16.0, 0.0, -0.02, -0.22), (17.0, -0.27, -0.10, -0.12), (18.0, -0.31, -0.06, -0.11), (19.0, -0.21, -0.03, -0.11),
         (20.0, -0.16, -0.02, -0.11), (21.0, -0.04, -0.04, -0.11)]
TL_R0 = [(0.0, None), (3.0, (0.03, 0.12, 0.03)), (5.0, (0.13, 0.13, 0.03)), (6.0, (0.13, 0.12, 0.23)), (8.0, (-0.03, 0.01, 0.17)),
         (10.0, (-0.09, 0.0, 0.19)), (13.0, (-0.09, 0.0, 0.19)), (14.0, (-0.10, 0.0, 0.06)), (15.0, (-0.04, -0.02, 0.25)),
         (17.0, (-0.04, -0.02, 0.25)), (18.0, (-0.15, 0.03, 0.08)), (21.0, (-0.15, 0.03, 0.0))]
# json "b5_ck_r0": true -> o buoc B R0 CUNG nang gau len toi da (b5_qd_lift) roi di QUA DINH DAU toi b5_qd_sau (de manh, b5_ck_t s, nhu v2),
# CUNG LUC R1 mang co ao ra sau dau -> ao khong cang giua 2 kep. Quy tac: R0 gan dau (< 0.15 m ngang) ma kep thap hon dinh dau + b5_qd_tren -> dung di.
B5_CK_R0, B5_CK_T, B5_CK_QUA_T = False, 3.0, 8.0
B5_QD_KET_T = 0.0           # json "b5_qd_ket_t" (>0): QUA kep khong tien them 1 cm ve sau trong b5_qd_ket_t s -> "KHONG QUA DUOC DAU", dung, KHONG ha
B5_QD_CHO_CUA, B5_QD_CUA_MAX = False, 4.0   # json "b5_qd_cho_cua": CHI HA khi runner bao CA 2 ban tay da ra khoi cua tay ao (cho toi da them b5_qd_cua_max s)
B5_QD_MOC_HA = ""             # json "b5_qd_moc_ha": luu MOC DAY DU ngay luc bat dau ha (vd "moc_qd_truoc_ha")
B5_SAT_BEN = 0.0                       # json "b5_sat_ben": -1 = luon sang ben PHAI nguoi, +1 = TRAI, 0 = ben R0 dang dung
B5_DAU_Z, B5_DAU_CAO = 0.9537, 0.12    # khop dau seed 42 + dinh dau uoc luong 12 cm (TAM THOI, nhu cong_cu)
B6_TAY = [((0.1721, 0.3103, 0.9933), (0.0857, 0.5133, 0.878)),      # R0: khuyu T, vai T  (28/11 LUAT: camera; khuyu = 55% vai->co tay)
          ((-0.1512, 0.178, 0.9926), (-0.2059, 0.3865, 0.8775))]    # R1: khuyu P, vai P
B2_HA_TRUOC = False         # json "b2_ha_truoc": true -> sau DE: HA truoc roi NANG2 (nhu demo7 147-148 s)
# TAM THOI (seed 42, tu metadata danh gia + uoc luong): diem nguoi tren mat san (x, y)
B2_NGUOI = {"vai T": (0.0857, 0.5133), "khuyu T": (0.1721, 0.3103), "co tay T": (0.2428, 0.1442), "ngon T": (0.2914, 0.0458), "vai P": (-0.2059, 0.3865), "khuyu P": (-0.1512, 0.178), "co tay P": (-0.1065, 0.0074), "ngon P": (-0.0675, -0.0878), "co": (-0.0855, 0.4935), "than/ghe": (-0.0855, 0.4935), "goi T": (0.1314, 0.1384), "goi P": (0.0, 0.0982)}   # 28/11 LUAT: diem co the tu CAMERA (cong_cu/diem_nguoi_camera.py, docs/diem_nguoi_camera.json), khuyu = 55% vai->co tay, co/than = dau uoc luong, goi = mat truoc ong quan
ANH_CHI = None              # json "anh_chi": ["KHE_DO_XONG"] -> chi chup anh co tag bat dau bang cac chuoi nay (tat anh tung khung)
KHE_DUNG = True             # json "khe_dung": true -> xong MO_KHE la xong MANG (bo VE_LAN/DI_NGANG/DI_TOI)
KHE_LIFT = 1.00             # ngang tay nguoi (demo7 R0 1.00 / R1 0.91 luc cham nguoi)
KHE_NAC, KHE_MAX = 15.0, 90.0
KHE_CHO = 1.5               # s cho vai lang sau moi nac truoc khi doc xanh_dam
KHE_CACH = ["pitch", "roll", "ca2"]
KHE_PITCH_DAU = -1.0        # 2 robot CUNG dau pitch (cung mat phang tay); am = nhu demo (XO_TAY pitch -0.83)
KHE_CHON = True             # json "khe_chon": false -> thu xong ve goc luc gap (khong chon theo xanh_dam)
KHE_ROLL_DAU = 1.0          # roll DOI XUNG: R0 += dau*goc, R1 -= dau*goc (luc gap R0 -0.6, R1 +0.6 -> dau +1 = quay ve 0 truoc)


def cmd(err, rate, gain=6.0):
    return float(np.clip(gain * err / rate, -1, 1))


def giu_arm_lenh(ref, cur):
    """Lenh arm giu arm o ref (B4/B5, json giu_arm)."""
    return float(np.clip(cmd(ref - cur, RATE["arm"], ARM_GAIN), -ARM_CLIP, ARM_CLIP))


_MASK_CACHE = {}               # 19/11: masks cua cung 1 anh trong 1 buoc chi tinh 1 lan (xoa dau moi buoc trong step)


def masks(img):
    img = np.asarray(img)
    key = (img.__array_interface__["data"][0], img.shape, img.strides)
    hit = _MASK_CACHE.get(key)
    if hit is not None:
        return hit
    im = img[..., :3].astype(np.int16); r, g, b = im[..., 0], im[..., 1], im[..., 2]   # 19/11: int16 nhanh 4x, ket qua y het
    out = ((b > r + 60) & (b > g + 60), (r > 170) & (g > 170) & (b < 110))
    _MASK_CACHE[key] = out
    return out


def yaw_of(q):
    return float(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))


def drive(a, r, vx, vy, yaw, vmax=0.6):
    # van toc mong muon (toa do the gioi) -> lenh fwd/left cua robot r (dau +1, da kiem tra tu demo)
    f = vx * np.cos(yaw) + vy * np.sin(yaw)
    l = -vx * np.sin(yaw) + vy * np.cos(yaw)
    a[r, 0] = float(np.clip(f, -vmax, vmax))
    a[r, 1] = float(np.clip(l, -vmax, vmax))


def wrap(v):
    return float((v + np.pi) % (2 * np.pi) - np.pi)


def do_khe(img):
    """Camera dau: KHE giua 2 dai vang (2 lop gau). Moi cot (va moi hang - lay chieu co dien tich lon hon): khoang trong giua
    2 doan vang lien tiep, rong 3..80 px, >= 60 % la toi (bong) hoac xanh dam (long ao) -> 1 khe; lay khe rong nhat moi cot.
    Tra (rong_max px, rong_trung_vi px, so_cot_co_khe, dien_tich px)."""
    im = np.asarray(img)[..., :3].astype(np.int16)
    r, g, b = im[..., 0], im[..., 1], im[..., 2]
    yel = (r > 170) & (g > 170) & (b < 110)
    toi = ((b > r + 40) & (b > g + 40) & (b < 180) & (r < 60)) | (im.max(-1) < 70)
    best = (0, 0.0, 0, 0)
    for yv, tv in ((yel, toi), (yel.T, toi.T)):
        w = []
        for x in range(yv.shape[1]):
            ys = np.flatnonzero(yv[:, x])
            if len(ys) < 2:
                continue
            m = 0
            for j in np.flatnonzero(np.diff(ys) > 3):
                a0, a1 = ys[j] + 1, ys[j + 1]
                if a1 - a0 <= 80 and tv[a0:a1, x].mean() >= 0.6:
                    m = max(m, a1 - a0)
            if m:
                w.append(m)
        if w and sum(w) > best[3]:
            best = (int(max(w)), float(np.median(w)), len(w), int(sum(w)))
    return best


def blue_center(hb):
    n = int(hb.sum())
    if n <= 400:
        return n, -1.0, -1.0
    ys, xs = np.nonzero(hb)
    return n, float(xs.mean()), float(ys.mean())


def hem_corner(img, cy, r):
    """Camera dau: goc GAU AO phia robot r (2 dau dai vang o phia duoi tam ao).
    robot_0 dung ben phai -> goc ben phai anh (cot lon nhat); robot_1 -> goc ben trai."""
    yel = masks(img)[1]
    ys, xs = np.nonzero(yel[int(max(cy, 0)):])
    if len(xs) < 30:
        return None
    ys = ys + int(max(cy, 0))
    band = ys >= np.percentile(ys, 40)              # chi lay dai vang duoi cung (gau), bo co ao
    xs, ys = xs[band], ys[band]
    u = float(np.percentile(xs, 98)) if r == 0 else float(np.percentile(xs, 2))
    v = float(np.median(ys[np.abs(xs - u) < 6])) if np.any(np.abs(xs - u) < 6) else float(np.median(ys))
    return u, v


VIDEO_HTML = r'''<!doctype html><html><head><meta charset="utf-8"><title>Video lan chay</title>
<style>body{background:#111;color:#eee;font-family:monospace;margin:10px}img{width:100%;max-width:1600px;image-rendering:pixelated;display:block}
.cap{display:flex;font-size:13px;margin:4px 0;max-width:1600px}.cap div{flex:1;text-align:center}#txt{font-size:16px;margin:6px 0;white-space:pre}
button{font-size:16px;margin-right:6px}input[type=range]{width:100%;max-width:1600px}</style></head><body>
<div id="txt"></div><div class="cap"><div>overview</div><div>r0 wrist</div><div>r1 wrist</div><div>r0 head</div><div>r1 head</div></div>
<img id="im"><input type="range" id="sl" min="1" value="1"><div>
<button onclick="play=!play">Chay / Dung</button><button onclick="go(i-1)">&lt; lui</button><button onclick="go(i+1)">toi &gt;</button>
toc do <select id="sp"><option value="1">x1</option><option value="2" selected>x2</option><option value="4">x4</option><option value="8">x8</option></select></div>
<script src="info.js"></script><script>
var N=INFO.length,i=1,play=true,im=document.getElementById('im'),sl=document.getElementById('sl'),tx=document.getElementById('txt');sl.max=N;
function p(n){return String(n).padStart(5,'0')}
function f(a){return a.s+'  xanh_dam='+a.xanh_dam+'  dz='+a.dz}
function go(k){i=Math.max(1,Math.min(N,k));im.src='f_'+p(i)+'.png';sl.value=i;var d=INFO[i-1];
tx.textContent='t='+d.t+' s   ('+i+'/'+N+')   '+d.mode+'\nR0: '+f(d.r0)+'\nR1: '+f(d.r1);}
sl.oninput=function(){go(+sl.value)};go(1);
(function loop(){setTimeout(function(){if(play&&i<N)go(i+1);loop()},250/(+document.getElementById('sp').value))})();
</script></body></html>
'''


def save_png(path, img, level=6):
    img = np.ascontiguousarray(img[..., :3], dtype=np.uint8)
    h, w = img.shape[:2]
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(h))
    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, level)) + chunk(b"IEND", b""))


def mark(img, x, y, col, size=6):
    h, w = img.shape[:2]
    x, y = int(round(x)), int(round(y))
    for d in (-1, 0, 1):
        if 0 <= y + d < h:
            img[y + d, max(0, x - size):min(w, x + size + 1)] = col
        if 0 <= x + d < w:
            img[max(0, y - size):min(h, y + size + 1), x + d] = col


def box(img, r0, r1, c0, c1, col):
    img[r0, c0:c1] = col
    img[r1 - 1, c0:c1] = col
    img[r0:r1, c0] = col
    img[r0:r1, c1 - 1] = col


class Arm:
    """May trang thai gap gau ao cho 1 robot."""

    def __init__(self, r):
        self.r, self.k = r, 0
        self.s, self.t0, self.ok, self.lost, self.opened = "IDLE", 0.0, None, None, False
        self.cpre, self.arm_t, self.hold_t, self.kep, self.fails = 0, 0.3, None, 0.0, 0
        self.tries, self.first_ok = 0, None
        self.events = []
        self.fresh = False
        self.dk = (0, -1.0, -1.0)
        self.dn, self.dt = None, None   # SLIDE: do sau vai gan nhat / dau ngon (m)
        self.ug = 0                     # SLIDE: so diem VAI ngay giua/duoi 2 dau ngon (hang 138-175) tren camera co tay       # xanh dam tren camera co tay: (so diem, cot trung vi, hang trung vi)
        self.dz = None                  # DEPTH camera co tay: (n diem vai giua 2 ngon, depth trung vi m, depth gan nhat m)
        self.ftx = None                 # vi tri dau ngon (he base): x = huong tay vuon, y = ngang
        self.fty = None
        self.ftz = None                 # do cao dau ngon thap nhat (m, he base) tu fingertip_position_base
        self.tilt, self.tilt0 = 0.0, 0.0  # do nghieng de robot (do), cap nhat moi buoc
        self.farm0 = 0.3
        self.y_ref, self.lift_t, self.lchk, self.contact = 0.0, 0.5, (0.0, 0.5), 0.45

    def recipe(self):
        # r000 7h30: thu lan 2 dung cong thuc so 1 (demo cu: lift 0.537, roll 2.76) -> 2 tay vuon len than ao, nhin len troi.
        # Moi lan thu deu dung cong thuc 0 (tu the da chon); moi lan thu lai chi ep sau them 1 cm (xem LOWER).
        return RECIPES[self.r][0]

    def go(self, s, t):
        self.s, self.t0, self.ok, self.lost, self.opened = s, t, None, None, False
        self.fresh = True
        if s == "PUSH":
            self.seq_ok = False
        print(f"[R{self.r}] >>> {s} t={t:.1f} cong_thuc={self.k % len(RECIPES[self.r])}", flush=True)

    def wrist(self, jp, tgt, a):
        for j in range(3):
            e = tgt[j] - float(jp[8 + j])
            a[self.r, 5 + j] = 0.0 if abs(e) < 0.03 else float(np.clip(1.5 * e, -0.5, 0.5))
        return np.abs(tgt - jp[8:11])

    def nang_kep(self, t, jp):
        """e5: mat ban ep ngon duoi -> kep tu dong (jp[11] giam tu 0.50). Nang dan dau ngon len toi khi het bi ep."""
        nang = getattr(self, "nang", 0.0)
        if KEP_EP > 0 and float(jp[11]) < KEP_EP and nang < 0.03:
            nang += 0.0005
            if int(t * 2) != int((t - 0.05) * 2):
                print(f"[R{self.r}] NGON BI EP (kep {float(jp[11]):.3f} < {KEP_EP}) -> nang ngon them, tong {nang * 1000:.1f} mm", flush=True)
        self.nang = nang
        return nang

    def step(self, t, jp, bp, n, cx, cy, cloth, hem, other_ready, other_holding, a):
        r = self.r
        lift, arm = float(jp[3]), float(jp[4:8].sum())
        lt, Rt, wy, wp, wr = self.recipe()
        tw = np.array([wy, wp, wr])
        tgt = self.contact + CONTACT_UP + LIFT_UP
        hx, hy = HEAD_T[r]
        ex, ey = cx - hx, hy - cy
        s = self.s
        fresh, self.fresh = self.fresh, False   # True o buoc dau tien cua moi trang thai

        def hold_arm():
            a[r, 4] = float(np.clip(cmd(self.arm_t - arm, RATE["arm"], 3.0), -0.5, 0.5))

        if s == "NAV":                      # dua ao ve dung cho tren camera dau (giong demo)
            a[r, 3] = cmd(LIFT_T - lift, RATE["lift"])
            if n > 400:
                self.lost = None
                a[r, 1] = -float(np.clip(ex / 80, -1, 1)) * 0.5
                a[r, 0] = float(np.clip(ey / 60, -1, 1)) * 0.5
                if abs(ex) < NAV_TOL and abs(ey) < 8 and abs(LIFT_T - lift) < 0.02:
                    self.ok = self.ok or t
                    if t - self.ok > 0.5:
                        self.go("OPEN", t)
                else:
                    self.ok = None
            else:
                self.lost = self.lost or t
                if t - self.lost > 2:
                    self.go("LOST", t)
            if t - self.t0 > 20:
                print(f"[R{self.r}] di toi goc gau het gio (lech {ex:.0f},{ey:.0f} px)", flush=True)
                self.go("OPEN", t)

        elif s == "OPEN":
            a[r, 3] = cmd(LIFT_T - lift, RATE["lift"])
            if not self.opened:
                a[r, 8] = -1.0
                self.opened = True
            if t - self.t0 > 1.0:
                self.go("PREP", t)

        elif s == "PREP":
            el, ea = HOVER_LIFT - lift, 0.02 - arm     # thu tay, kep o tren cao (tranh dap vao mep ban)
            a[r, 3] = cmd(el, RATE["lift"])
            a[r, 4] = cmd(ea, RATE["arm"])
            we = self.wrist(jp, tw, a)
            if abs(el) < 0.02 and abs(ea) < 0.03 and np.all(we < 0.06):
                self.ok = self.ok or t
                if t - self.ok > 0.3:
                    self.go("REACH", t)
            else:
                self.ok = None
            if t - self.t0 > 14:
                self.go("REACH", t)

        elif s == "REACH":                  # vuon toi truoc gau ao, kep o do cao an toan tren mat ban
            if fresh:
                self.y_ref = float(bp[1])       # chot vi tri de luc vuon (de bi day lui thi khong vuon duoi theo)
            self.arm_t = float(np.clip(Rt + self.y_ref + ARM_OFS, 0.02, 0.50))
            a[r, 3] = cmd(HOVER_LIFT - lift, RATE["lift"])
            self.wrist(jp, tw, a)
            ea = self.arm_t - arm
            a[r, 4] = float(np.clip(cmd(ea, RATE["arm"], 3.0), -REACH_V, REACH_V))   # 07/11: vuon cham (REACH_V)
            if (abs(ea) < 0.015 and abs(HOVER_LIFT - lift) < 0.02) or t - self.t0 > 10:
                print(f"[R{r}] vuon {arm:.3f} -> ha xuong {LOW[0] + DLIFT + FIND_UP:.3f}, rut tay cho toi khi dau ngon o mep gau", flush=True)
                self.go("FIND", t)

        elif s == "FIND":                   # DIRECT: kep cach mat ban 5 cm, rut tay ve cho toi khi dau ngon nam dung mep gau
            # anh sm r000: vuon theo demo thi dau ngon nam QUA gau 5-10 cm (tren than ao) -> phai rut ve.
            # camera co tay: gau (vang) hien o phia duoi anh (gan co tay) khi ngon con qua xa; rut tay -> vang di len.
            if fresh:
                self.farm0, self.ok = arm, None
                self.arm_t = arm
            # do cao tim gau theo DAU NGON (input fingertip_position_base), khong theo so lift co dinh:
            # r000 20h: co tay thang -> lift 0.435 la cham ban (ngon_z 0.575) -> ngon quet tren mat ban. Muon ngon cao hon ban FIND_UP.
            hgt = (lift + (TABLE_Z + FIND_UP - self.ftz)) if self.ftz is not None else (LOW[0] + DLIFT + FIND_UP)
            a[r, 3] = cmd(hgt - lift, RATE["lift"], 3.0)
            self.wrist(jp, tw, a)
            hold_arm()
            # SLIDE: rut tay cho toi khi GIUA 2 NGON KHONG CON VAI (ngon dung truoc mep gau, tren mat ban)
            ncl = self.ug
            dtip = self.dt if self.dt is not None else D_TIP
            gap = (self.dn - dtip) if self.dn is not None else 9.0     # mep vai gan nhat nam TRUOC dau ngon bao xa (m)
            if abs(hgt - lift) > 0.015:
                pass
            elif gap > SLIDE_GAP + FIND_XA and arm < self.farm0 + 0.30:
                # e3 anh 17.3 s: REACH vuon qua gau len than ao -> ngon duoi (co tay nghieng) quet LAT GAU AO.
                # -> REACH dung truoc gau (arm_ofs am), o day vuon toi CHAM 1 mm/buoc cho toi khi mep gau con cach SLIDE_GAP..SLIDE_GAP+FIND_XA
                self.ok = None
                if abs(self.arm_t - arm) < 0.015:
                    self.arm_t = min(0.50, self.arm_t + 0.001)
            elif gap > SLIDE_GAP:
                self.ok = self.ok or t
                if t - self.ok > 0.3:
                    print(f"[R{r}] NGON DUNG TRUOC GAU AO (mep vai cach dau ngon {gap:.3f} m: vai {self.dn} ngon {dtip:.3f}) arm={arm:.3f} -> ha sat ban roi day tu tu vao", flush=True)
                    self.events.append(f"R{r}_truoc_gau")
                    self.go("LOWER", t)
            else:
                self.ok = None
                if abs(self.arm_t - arm) < 0.015:
                    self.arm_t = max(0.05, self.farm0 - 0.20, self.arm_t - 0.002)
            if int(t * 2) != int((t - 0.05) * 2):
                print(f"[R{r}] lui tay ra truoc gau: mep_vai_truoc_ngon={gap:.3f} (vai {self.dn} ngon {self.dt}) mau_vai={ncl} arm={arm:.3f} ngon_z={self.ftz if self.ftz is not None else -1:.3f}", flush=True)
            _end = (self.arm_t <= max(self.farm0 - FIND_MAX, 0.02) + 1e-3
                    or self.arm_t >= min(self.farm0 + FIND_FWD, 0.52) - 1e-3 or t - self.t0 > 25)
            if _end:
                print(f"[R{r}] het tam tim (arm={arm:.3f}, gioi han them {FIND_FWD}) ngon_x={self.ftx if self.ftx is not None else -1:.3f} -> ha xuong kep o day", flush=True)
                self.events.append(f"R{r}_khong_thay_mep_gau")
                self.go("LOWER", t)

        elif s == "LOWER":                  # ha tu tu cho toi khi kep cham vai / mat ban (tu do do cao ban)
            if fresh:
                self.lift_t, self.lchk = lift, (t, lift)
                self.nang = 0.0
                self.tilt0 = self.tilt
            goal = LOW[0] + DLIFT - 0.01 * min(self.k, 3)    # DIRECT: do cao gap demo; moi lan thu lai ep sau them 1 cm
            if abs(self.arm_t - arm) < 0.01:           # tay da ve dung cho thi moi ha
                if self.ftz is not None:
                    # do cao theo DAU NGON (dung cho MOI goc co tay): duoc ha toi khi dau ngon thap hon mat ban 1 cm.
                    # (r008 22h: co tay thang -> san cu goal-0.04=0.56 lai KEO TAY LEN lift 0.60, ngon_z 0.78 -> kep vao khong khi)
                    floor_ = min(self.lift_t, lift - (self.ftz - (TABLE_Z - 0.01)))
                else:
                    floor_ = goal
                gan = self.ftz is not None and self.ftz < TABLE_Z + 0.03      # con < 3 cm toi mat ban: ha CHAM (khong dap kep xuong ban)
                self.lift_t = max(floor_, self.lift_t - DOWN_V * 2.5 * (0.2 if gan else 1.0) * 0.05)
            a[r, 3] = cmd(self.lift_t - lift, RATE["lift"], 3.0)
            self.wrist(jp, tw, a)
            hold_arm()
            ep = KEP_EP > 0 and float(jp[11]) < KEP_EP and not fresh
            if ep:
                print(f"[R{r}] NGON BI EP khi ha (kep {float(jp[11]):.3f}) -> dung ha, coi nhu cham ban", flush=True)
            if self.ftz is not None and (self.ftz <= TABLE_Z + FT_CLEAR or ep) and not fresh:
                self.contact = lift - CONTACT_UP
                print(f"[R{r}] DAU NGON CHAM MAT BAN: ngon_z={self.ftz:.3f} (ban {TABLE_Z}) lift={lift:.3f} -> kep", flush=True)
                self.events.append(f"R{r}_ha_xong")
                self.go("PUSH", t)
            else:
                hard = self.tilt - self.tilt0 > TILT_HARD or self.tilt > 6.0
                if (self.ftz is None and (abs(lift - goal) < 0.008 or lift < goal - 0.035)) or hard or (t - self.t0 > 12):
                    self.contact = (lift if hard else goal) - CONTACT_UP   # de buoc sau giu dung do cao nay
                    print(f"[R{r}] ha toi lift={lift:.3f} (muon {goal:.3f}, nghieng them {self.tilt - self.tilt0:.1f} do"
                          f"{' -> DUNG VI NGHIENG' if hard else ''}) -> kep", flush=True)
                    self.events.append(f"R{r}_ha_xong")
                    self.go("PUSH", t)

        elif s == "PUSH":                   # nang nhe 1 cm, day tay them 3 cm cho ngon trong luon vao lo gau
            if SEQ_PUSH and r == 1 and not self.seq_ok:
                if other_ready or other_holding or t - self.t0 > SEQ_MAX:
                    print(f"[R1] {'R0 da luon khe xong' if (other_ready or other_holding) else 'cho R0 qua lau'} -> R1 bat dau day", flush=True)
                    self.seq_ok, self.t0, fresh = True, t, True      # tinh gio + moc than_lui tu luc bat dau day
                else:                                                # R1 dung cho: ngon duoi sat ban, chua day
                    if self.ftz is not None:
                        a[r, 3] = cmd(TABLE_Z + SLIDE_H + self.nang_kep(t, jp) - self.ftz, RATE["lift"], 3.0)
                    self.wrist(jp, tw, a)
                    hold_arm()
                    return
            if fresh:
                self.events.append(f"R{r}_chinh_tay_xong")
                # anh mau cua thay (9h18): kep sat mat ban, GOC AO nam giua 2 ngon, ngon TRONG ngay mieng lo gau
                # -> day thang toi: ngon trong luon vao lo gau, ngon ngoai di ngoai suon ao -> khep = kep suon ao
                # anh r000 23h10: day CO DINH 5 cm -> robot_0 trung gau, robot_1 con thieu 3-4 cm (gau o hang ~118, ngon o ~138).
                # -> day THEO PHAN HOI: tang tay cho toi khi hang duoi cua dai vang (hemy) cham hang dau ngon PUSH_ROW,
                # do o do cao da ha (cung hinh hoc luc kep). Toi da PUSH_MAX.
                self.arm_t, self.parm0, self.pok, self.py0 = arm, arm, None, float(bp[1])
            a[r, 3] = cmd(self.contact + CONTACT_UP - lift, RATE["lift"], 3.0)
            self.wrist(jp, tw, a)
            hold_arm()
            hard = self.tilt - self.tilt0 >= TILT_HARD
            # day TU TU sat mat ban: khi vai lot vao giua 2 ngon thi day them SLIDE_IN roi kep
            if fresh:
                self.sl_in = None
            if self.ftz is not None:        # giu DAU NGON cach mat ban SLIDE_H (r016/017: ngon ep xuong 0.536-0.555 < ban 0.57 -> ma sat day LUI ca robot, dung sau 3 cm)
                a[r, 3] = cmd(TABLE_Z + SLIDE_H + self.nang_kep(t, jp) - self.ftz, RATE["lift"], 3.0)
            ncl = self.ug
            dtip = self.dt if self.dt is not None else D_TIP
            gap = (self.dn - dtip) if self.dn is not None else 9.0
            if self.sl_in is None and gap <= 0.005:
                self.sl_in = arm
                print(f"[R{r}] MEP GAU DA TOI DAU NGON (gap {gap:.3f} m, mau_vai={ncl}, xanh_dam={self.dk[0]}) arm={arm:.3f} -> day them {SLIDE_IN} m", flush=True)
            # 06/11: luon gioi han quang day <= SLIDE_MAX (c5: day 14 cm -> ui gau ao don len, anh 31.8 s)
            tgt = min(0.52, self.parm0 + SLIDE_MAX, (self.sl_in + SLIDE_IN) if self.sl_in is not None else 9.0)
            cao_du = self.ftz is None or self.ftz > TABLE_Z + SLIDE_H - 0.004   # NANG NGON LEN DU CAO roi moi day (test offline: day khi ngon con cham ban -> ket)
            if not hard and cao_du and abs(self.arm_t - arm) < 0.012:
                self.arm_t = min(tgt, self.arm_t + SLIDE_V)
            # e2 (07/11): ngon chui vao khe -> het can, tay tu vuon qua tgt 8 cm; lenh rut ve keo ca than robot toi 6 cm
            # -> KHONG rut tay ve: giu tay o cho hien tai va ket thuc day
            qua_sau = arm > tgt + 0.01
            if qua_sau:
                self.arm_t = arm
            if int(t * 2) != int((t - 0.05) * 2):
                print(f"[R{r}] truot vao: than_lui={float(bp[1]) - self.py0:.3f} lift={lift:.3f} mep_vai_truoc_ngon={gap:.3f} mau_vai={ncl} xanh_dam={self.dk[0]} da day {arm - self.parm0:.3f} m ngon_z={self.ftz if self.ftz is not None else -1:.3f}", flush=True)
            lui = float(bp[1]) - self.py0
            if GIU_THAN > 0 and lui > 0.003:         # than bi day lui -> banh xe day toi bu lai
                a[r, 0] = float(np.clip(GIU_THAN * lui, 0.0, 0.15))
            if ((self.arm_t >= tgt - 1e-3 and abs(self.arm_t - arm) < 0.008) or hard or t - self.t0 > SLIDE_T
                    or lui > SLIDE_LUI or qua_sau):
                ly = ("TAY VUON QUA SAU" if qua_sau else "du tam" if self.arm_t >= tgt - 1e-3 else "NGHIENG" if hard else "het gio" if t - self.t0 > SLIDE_T else "THAN BI DAY LUI")
                # e2: READY/CLOSE ha tay ve do cao luc LOWER (lift 0.395) trong khi luc day lift da 0.44 -> ep ngon xuong 4.5 cm, robot NGHIENG 8 do
                # -> giu DO CAO HIEN TAI cho cac buoc sau
                self.contact = lift - CONTACT_UP
                print(f"[R{r}] day ngon vao gau xong (truot, ly do: {ly}, than lui {lui:.3f} m): arm={arm:.3f} vai_giua_ngon={ncl} xanh_dam={self.dk[0]} "
                      f"{'CO VAI' if self.sl_in is not None else 'KHONG CO VAI giua ngon'}", flush=True)
                self.events.append(f"R{r}_day_vao_gau")
                self.go("KEO" if KEO_N[r] > 0 else "READY", t)

        elif s == "KEO":                    # cach cua thay: ngon dang trong khe gau -> keo ngang ra ngoai toi 2 goc gau, giu nguyen do cao
            if fresh:
                self.kx0 = float(bp[0])
            if self.ftz is not None:
                a[r, 3] = cmd(TABLE_Z + SLIDE_H + self.nang_kep(t, jp) - self.ftz, RATE["lift"], 3.0)
            self.wrist(jp, tw, a)
            hold_arm()
            sgn = -1.0 if r == 0 else 1.0       # robot_1 dung ben +x cua robot_0 (R1_OFFSET_X) -> ra ngoai: r0 ve -x, r1 ve +x
            moved = (float(bp[0]) - self.kx0) * sgn
            kn = KEO_N[r]
            if moved < kn:
                drive(a, r, sgn * KEO_V, 0.0, yaw_of(bp[3:7]), vmax=KEO_V)
            if int(t * 2) != int((t - 0.05) * 2):
                print(f"[R{r}] keo ra goc gau: da keo {moved:.3f}/{kn:.3f} m xanh_dam={self.dk[0]} ngon_z={self.ftz if self.ftz is not None else -1:.3f}", flush=True)
            if moved >= kn or t - self.t0 > 8.0:
                print(f"[R{r}] keo ra goc gau xong: {moved:.3f} m ({'du' if moved >= kn else 'HET GIO'}) xanh_dam={self.dk[0]}", flush=True)
                self.events.append(f"R{r}_keo_ra_goc")
                self.contact = lift - CONTACT_UP      # e2: READY giu do cao hien tai, khong ep ngon xuong
                self.go("READY", t)

        elif s == "READY":                  # cho robot kia, roi 2 robot dong kep cung luc
            a[r, 3] = cmd(self.contact + CONTACT_UP - lift, RATE["lift"])
            self.wrist(jp, tw, a)
            hold_arm()
            if t - self.t0 > 0.5 and (other_ready or other_holding or t - self.t0 > READY_WAIT):
                self.go("CLOSE", t)

        elif s == "CLOSE":
            a[r, 8] = 1.0
            we = np.abs(tw - jp[8:11])
            print(f"[R{r}] CLOSE lift={lift:.3f}(cham o {self.contact:.3f}) arm={arm:.3f} y={float(bp[1]):.2f} "
                  f"ngon_z={self.ftz if self.ftz is not None else -1:.3f} ngon_x={self.ftx if self.ftx is not None else -1:.3f} ngon_y={self.fty if self.fty is not None else -1:.3f} dz={self.dz} vai={cloth} gau={hem} sai_co_tay=({we[0]:.2f},{we[1]:.2f},{we[2]:.2f})", flush=True)
            self.events.append(f"R{r}_dong_kep")
            self.go("WAIT", t)

        elif s == "WAIT":
            if fresh:
                self.wup, self.wok = 0.0, None
            fk = float(jp[11])
            # 06/11: KHONG nhich tay len, KHONG xet do mo ngon. Moi truong dinh ao vao kep bang code khi kep da dong
            # va dung yen GRAB_SETTLE_FRAMES (log r033: R1 "grabbed 256 particles" du ngon mo 0.341) -> dung yen GRAB_HOLD s roi nang.
            a[r, 3] = cmd(self.contact + CONTACT_UP - lift, RATE["lift"], 3.0)
            self.wrist(jp, tw, a)
            hold_arm()
            if t - self.t0 > GRAB_HOLD:
                print(f"[R{r}] kep da khep: ngon={fk:.3f} (nhich len {self.wup * 100:.1f} cm) lift={lift:.3f}", flush=True)
                self.cpre, self.kep = cloth, float(jp[11])
                # demo1: gap xong robot_0 vua nang nhe vua THU TAY ve (arm 0.24 -> 0) -> keo lop tren, mo mieng gau ao
                self.arm_t = max(0.02, self.arm_t - DRAG_BACK)
                self.go("LIFT", t)

        elif s == "LIFT":
            err = tgt - lift
            a[r, 3] = cmd(err, RATE["lift"], 4.0)
            self.wrist(jp, tw, a)
            hold_arm()
            if abs(err) < 0.02 or t - self.t0 > 5:
                self.go("CHECK", t)

        elif s == "CHECK":                  # nang len: camera co tay van dinh vai = cam duoc
            a[r, 3] = cmd(tgt - lift, RATE["lift"], 4.0)
            self.wrist(jp, tw, a)
            hold_arm()
            if t - self.t0 > 1.0:
                # 06/11: KHONG xet do mo ngon (r034: R0 "grabbed 256 particles" ma ngon chi 0.099 < KEP_HELD -> bao TRUOT
                # roi tu mo kep lam rot ao). Chi xet camera co tay van thay vai sau khi nang.
                vd_ = getattr(self, "vai_dau", -1)
                good = cloth >= CHECK_VAI_MIN or (CHECK_DAU_MIN > 0 and vd_ >= CHECK_DAU_MIN)
                print(f"[R{r}] CHECK vai={cloth} vai_dau={vd_} (dong kep {getattr(self, 'vai_dau_close', -1)}) truoc={self.cpre} ngon_kep={self.kep:.3f}->{float(jp[11]):.3f} -> "
                      f"{'CAM DUOC' if good else 'TRUOT'}", flush=True)
                self.events.append(f"R{r}_{'CAM_DUOC' if good else 'TRUOT'}")
                self.tries += 1
                if self.first_ok is None:
                    self.first_ok = bool(good)
                if good:
                    self.hold_t = t
                    self.go("HOLD", t)
                else:
                    self.fails += 1
                    self.go("RESET", t)

        elif s == "HOLD":
            a[r, 3] = cmd(tgt - lift, RATE["lift"], 4.0)
            self.wrist(jp, tw, a)
            hold_arm()
            # 06/11: bo kiem tra KEP_LOST. Moi truong chi tha ao khi policy ra lenh MO kep, nen dang giu thi
            # KHONG BAO GIO tu mo kep (truoc day ngon 0.099 < KEP_LOST 0.106 -> RESET -> mo kep -> rot ao).

        elif s == "RESET":
            nxt = RECIPES[r][(self.k + 1) % len(RECIPES[r])][0]
            if fresh:
                self.rl0 = lift
            if t - self.t0 < 1.5:               # TRUOT: MO KEP + NANG TAY LEN 6 cm truoc, KHONG rut tay (khoi keo ao ve phia robot)
                a[r, 8] = -1.0
                a[r, 3] = cmd(self.rl0 + 0.06 - lift, RATE["lift"])
                self.wrist(jp, tw, a)
                hold_arm()
                return
            if not self.opened:
                a[r, 8] = -1.0
                self.opened = True
            a[r, 3] = cmd(nxt - lift, RATE["lift"])
            a[r, 4] = cmd(0.02 - arm, RATE["arm"])
            self.wrist(jp, tw, a)
            done = abs(arm - 0.02) < 0.03 and abs(nxt - lift) < 0.03 and t - self.t0 > 2
            if done or t - self.t0 > 10:
                self.k += 1
                self.go("NAV", t)       # can lai ao truoc khi thu lan nua (ao co the da bi xe dich)

        elif s == "DRESS":              # bo phoi hop dieu khien de, lift, arm ; o day chi giu co tay
            self.wrist(jp, tw, a)


def apply_params(path):
    """Doc bo tham so gap tu file JSON (checkpoint.json). Khong co file -> giu gia tri mac dinh."""
    global HEAD_T, CONTACT_UP, DRAG_BACK, RECIPES, GRASP_ONLY, SNAP, KQ_TIME
    global ARM_OFS, DLIFT, FIND_UP, GRAB_HOLD, FT_CLEAR, FIND_FWD
    global SLIDE_H, SLIDE_LUI, SLIDE_GAP, D_TIP, SLIDE_IN, SLIDE_V, SLIDE_MAX
    global DRESS_STEPS, KEO_NGANG, KEO_V, SEQ_PUSH, SEQ_MAX, GIU_THAN
    global REACH_V, SLIDE_T, NAV_TOL, FIND_XA, KEP_EP
    global CHECK_VAI_MIN, CHECK_DAU_MIN, GHI_CAM_CO_TAY, KHOA_DE_MEM, KHOA_DE_TUYET, DI_DEU, DI_DEU_TRE, KHOA_NGANG_MAX
    import json
    if not path or not str(path).endswith(".json") or not os.path.exists(str(path)):
        return None
    p = json.load(open(str(path)))
    HEAD_T = ((p.get("head_cx0", HEAD_T[0][0]), HEAD_T[0][1]), (p.get("head_cx1", HEAD_T[1][0]), HEAD_T[1][1]))
    CONTACT_UP = p.get("contact_up", CONTACT_UP)
    DRAG_BACK = p.get("drag_back", DRAG_BACK)
    lows = []
    for r in (0, 1):
        c0 = RECIPES[r][0]
        lows.append((LOW[0], LOW[1], p.get(f"wy{r}", c0[2]), p.get(f"wp{r}", c0[3]), p.get(f"wr{r}", c0[4])))
    RECIPES = ([lows[0]] + list(RECIPES[0][1:]), [lows[1]] + list(RECIPES[1][1:]))
    ARM_OFS = p.get("arm_ofs", ARM_OFS)
    DLIFT = p.get("dlift", DLIFT)
    FIND_UP = p.get("find_up", FIND_UP)
    FIND_FWD = float(p.get("find_fwd", FIND_FWD))
    GRAB_HOLD = float(p.get("grab_hold", GRAB_HOLD))
    CHECK_VAI_MIN = int(p.get("check_vai_min", CHECK_VAI_MIN))
    CHECK_DAU_MIN = int(p.get("check_dau_min", CHECK_DAU_MIN))
    GHI_CAM_CO_TAY = bool(p.get("ghi_cam_co_tay", GHI_CAM_CO_TAY))
    KHOA_DE_MEM = float(p.get("khoa_de_mem", KHOA_DE_MEM))
    KHOA_NGANG_MAX = float(p.get("khoa_ngang_max", KHOA_NGANG_MAX))
    KHOA_DE_TUYET = bool(p.get("khoa_de_tuyet", KHOA_DE_TUYET))
    DI_DEU = bool(p.get("di_deu", DI_DEU))
    DI_DEU_TRE = float(p.get("di_deu_tre", DI_DEU_TRE))
    FT_CLEAR = p.get("ft_clear", FT_CLEAR)
    CORNER_U[0] = p.get("corner_u0", CORNER_U[0])
    CORNER_U[1] = p.get("corner_u1", CORNER_U[1])
    SLIDE_GAP = float(p.get("slide_gap", SLIDE_GAP))
    SLIDE_H = float(p.get("slide_h", SLIDE_H))
    SLIDE_LUI = float(p.get("slide_lui", SLIDE_LUI))
    D_TIP = float(p.get("d_tip", D_TIP))
    SLIDE_IN = float(p.get("slide_in", SLIDE_IN))
    SLIDE_V = float(p.get("slide_v", SLIDE_V))
    SLIDE_MAX = float(p.get("slide_max", SLIDE_MAX))
    SLIDE_T = float(p.get("slide_t", SLIDE_T))
    SEQ_PUSH = bool(p.get("seq_push", SEQ_PUSH))
    SEQ_MAX = float(p.get("seq_max", SEQ_MAX))
    GIU_THAN = float(p.get("giu_than", GIU_THAN))
    KEO_NGANG = float(p.get("keo_ngang", KEO_NGANG))
    KEO_N[0] = float(p.get("keo_ngang0", KEO_NGANG))
    KEO_N[1] = float(p.get("keo_ngang1", KEO_NGANG))
    KEO_V = float(p.get("keo_v", KEO_V))
    KEP_EP = float(p.get("kep_ep", KEP_EP))
    FIND_XA = float(p.get("find_xa", FIND_XA))
    REACH_V = float(p.get("reach_v", REACH_V))
    NAV_TOL = float(p.get("nav_tol", NAV_TOL))
    DRESS_STEPS = int(p.get("dress_steps", DRESS_STEPS))
    GRASP_ONLY = bool(p.get("grasp_only", GRASP_ONLY))
    SNAP = bool(p.get("snap", SNAP))
    KQ_TIME = float(p.get("kq_time", KQ_TIME))
    global MANG_MOI, DUNG_SAU_MANG, MANG_LIFT, MANG_ARM, MANG_ARM_V, MANG_LUI, MANG_W, MANG_V, MANG_LAN_Y, MANG_Y
    MANG_MOI = bool(p.get("mang_moi", MANG_MOI))
    DUNG_SAU_MANG = bool(p.get("dung_sau_mang", DUNG_SAU_MANG))
    MANG_LIFT = float(p.get("mang_lift", MANG_LIFT))
    MANG_ARM = float(p.get("mang_arm", MANG_ARM))
    MANG_ARM_V = float(p.get("mang_arm_v", MANG_ARM_V))
    MANG_LUI = float(p.get("mang_lui", MANG_LUI))
    MANG_W = float(p.get("mang_w", MANG_W))
    MANG_V = float(p.get("mang_v", MANG_V))
    MANG_LAN_Y = float(p.get("mang_lan_y", MANG_LAN_Y))
    MANG_Y = float(p.get("mang_y", MANG_Y))
    global MANG_TRANH
    MANG_TRANH = None if p.get("mang_tranh") is None else float(p.get("mang_tranh"))
    global LAT_KEP, LAT_LIFT, LAT_W, LAT_LAN_DY, LAT_DICH_DY
    LAT_KEP = bool(p.get("lat_kep", LAT_KEP))
    LAT_YAW[0] = float(p.get("lat_yaw0", LAT_YAW[0]))
    LAT_YAW[1] = float(p.get("lat_yaw1", LAT_YAW[1]))
    LAT_LIFT = float(p.get("lat_lift", LAT_LIFT))
    LAT_W = float(p.get("lat_w", LAT_W))
    LAT_LAN_DY = float(p.get("lat_lan_dy", LAT_LAN_DY))
    LAT_DICH_DY = float(p.get("lat_dich_dy", LAT_DICH_DY))
    global MO_KHE, KHE_DUNG, KHE_LIFT, KHE_NAC, KHE_MAX, KHE_CHO, KHE_CACH, KHE_PITCH_DAU, KHE_ROLL_DAU
    MO_KHE = bool(p.get("mo_khe", MO_KHE))
    KHE_DUNG = bool(p.get("khe_dung", KHE_DUNG))
    KHE_LIFT = float(p.get("khe_lift", KHE_LIFT))
    KHE_NAC = float(p.get("khe_nac", KHE_NAC))
    KHE_MAX = float(p.get("khe_max", KHE_MAX))
    KHE_CHO = float(p.get("khe_cho", KHE_CHO))
    KHE_CACH = list(p.get("khe_cach", KHE_CACH))
    KHE_PITCH_DAU = float(p.get("khe_pitch_dau", KHE_PITCH_DAU))
    KHE_ROLL_DAU = float(p.get("khe_roll_dau", KHE_ROLL_DAU))
    global KHE_CHON, KHE_SAU, LUU_MOC
    KHE_SAU = str(p.get("khe_sau", KHE_SAU))
    global KHE_DICH
    KHE_DICH = p.get("khe_dich", KHE_DICH)
    LUU_MOC = bool(p.get("luu_moc", LUU_MOC))
    global KHE_KEP, KHE_DO_T, ANH_CHI, VID_FPS
    KHE_KEP = p.get("khe_kep", KHE_KEP)
    KHE_DO_T = float(p.get("khe_do_t", KHE_DO_T))
    ANH_CHI = p.get("anh_chi", ANH_CHI)
    VID_FPS = float(p.get("vid_fps", VID_FPS))
    global XO_TAY, XT_TAY, XT_LECH, XT_CAO, XT_V, XT_HA, XT_V_DE, XT_GIU, XT_LIFT_MAX, XT_XOAY
    XT_LIFT_MAX = float(p.get("xt_lift_max", XT_LIFT_MAX))
    XT_XOAY = float(p.get("xt_xoay", XT_XOAY))
    XO_TAY = bool(p.get("xo_tay", XO_TAY))
    XT_TAY = tuple(p.get("xt_tay", XT_TAY))
    XT_LECH = tuple(p.get("xt_lech", XT_LECH))
    XT_CAO = float(p.get("xt_cao", XT_CAO))
    XT_V = float(p.get("xt_v", XT_V))
    XT_HA = float(p.get("xt_ha", XT_HA))
    XT_V_DE = float(p.get("xt_v_de", XT_V_DE))
    XT_GIU = float(p.get("xt_giu", XT_GIU))
    global XT_DUONG, XT_YAW_NGUOI, XT_XA, XT_TRUOC, XT_KEP, XT_MOC
    XT_DUONG = bool(p.get("xt_duong", XT_DUONG))
    XT_YAW_NGUOI = float(p.get("xt_yaw_nguoi", XT_YAW_NGUOI))
    XT_XA = float(p.get("xt_xa", XT_XA))
    XT_TRUOC = float(p.get("xt_truoc", XT_TRUOC))
    XT_KEP = p.get("xt_kep", XT_KEP)
    XT_KEP = None if XT_KEP is None else float(XT_KEP)
    XT_MOC = str(p.get("xt_moc", XT_MOC))
    global XT_XOAY_TU_DONG, XT_XOAY_TOL, XT_XOAY_LAN, XT_GIU_ARM
    XT_XOAY_TU_DONG = bool(p.get("xt_xoay_tu_dong", XT_XOAY_TU_DONG))
    XT_XOAY_TOL = float(p.get("xt_xoay_tol", XT_XOAY_TOL))
    XT_XOAY_LAN = int(p.get("xt_xoay_lan", XT_XOAY_LAN))
    XT_GIU_ARM = bool(p.get("xt_giu_arm", XT_GIU_ARM))
    global XT_R1_DAT, XT_R1_DE, XT_R1_V, XT_R1_CACH_MIN
    XT_R1_DAT = bool(p.get("xt_r1_dat", XT_R1_DAT))
    XT_R1_DE = tuple(float(v) for v in p.get("xt_r1_de", XT_R1_DE))
    XT_R1_V = float(p.get("xt_r1_v", XT_R1_V))
    XT_R1_CACH_MIN = float(p.get("xt_r1_cach_min", XT_R1_CACH_MIN))
    global B2, B2_NANG, B2_RUT, B2_V, B2_HA, B2_GIU, B2_ARM_MIN
    B2 = bool(p.get("b2", B2))
    B2_NANG = float(p.get("b2_nang", B2_NANG))
    B2_RUT = float(p.get("b2_rut", B2_RUT))
    B2_V = float(p.get("b2_v", B2_V))
    B2_HA = float(p.get("b2_ha", B2_HA))
    B2_GIU = float(p.get("b2_giu", B2_GIU))
    B2_ARM_MIN = float(p.get("b2_arm_min", B2_ARM_MIN))
    global B2_DE, B2_DMIN, B2_NANG2, B2_MOC, B2_NGUOI
    B2_DE = float(p.get("b2_de", B2_DE))
    global B2_HA_KEP_Z, B2_RUT_TOI
    B2_RUT_TOI = None if p.get("b2_rut_toi") is None else float(p["b2_rut_toi"])
    B2_HA_KEP_Z = float(p.get("b2_ha_kep_z", B2_HA_KEP_Z))
    B2_DMIN = float(p.get("b2_dmin", B2_DMIN))
    global B2_CHUAN, B2_CHUAN_TT, B2_GO, B2_CHAN, B2_CACH, B2_THU_MAX
    B2_GO = bool(p.get("b2_go", B2_GO))
    B2_CHAN = float(p.get("b2_chan", B2_CHAN))
    B2_CACH = float(p.get("b2_cach", B2_CACH))
    B2_THU_MAX = int(p.get("b2_thu_max", B2_THU_MAX))
    B2_CHUAN = bool(p.get("b2_chuan", B2_CHUAN))
    B2_CHUAN_TT = tuple(tuple(float(v) for v in x) for x in p.get("b2_chuan_tt", B2_CHUAN_TT))
    B2_NANG2 = float(p.get("b2_nang2", B2_NANG2))
    global B2_NANG2_R
    B2_NANG2_R = [float(x) for x in p.get("b2_nang2_r", B2_NANG2_R)]
    B2_MOC = str(p.get("b2_moc", B2_MOC))
    global B3, B3_TIEN, B3_NANG, B3_V, B3_GIU, B3_MOC
    B3 = bool(p.get("b3", B3))
    B3_TIEN = float(p.get("b3_tien", B3_TIEN))
    B3_NANG = float(p.get("b3_nang", B3_NANG))
    B3_V = float(p.get("b3_v", B3_V))
    B3_GIU = float(p.get("b3_giu", B3_GIU))
    B3_MOC = str(p.get("b3_moc", B3_MOC))
    global B4, B4_TIEN, B4_DZ, B4_V, B4_BUOC, B4_GIU
    B4 = bool(p.get("b4", B4))
    B4_TIEN = float(p.get("b4_tien", B4_TIEN))
    B4_DZ = float(p.get("b4_dz", B4_DZ))
    B4_V = float(p.get("b4_v", B4_V))
    B4_BUOC = float(p.get("b4_buoc", B4_BUOC))
    B4_GIU = float(p.get("b4_giu", B4_GIU))
    global ARM_GAIN, ARM_CLIP, ARM_LECH, B4_MOC_BUOC
    ARM_GAIN = float(p.get("arm_gain", ARM_GAIN))
    ARM_CLIP = float(p.get("arm_clip", ARM_CLIP))
    ARM_LECH = float(p.get("arm_lech", ARM_LECH))
    global ARM_CHO_MAX
    ARM_CHO_MAX = float(p.get("arm_cho_max", ARM_CHO_MAX))
    B4_MOC_BUOC = float(p.get("b4_moc_buoc", B4_MOC_BUOC))
    global B6, B6_TIEN, B6_V, B6_NANG_TRUOC, B6_ARM_MAX, B6_GIU
    B6 = bool(p.get("b6", B6))
    B6_TIEN = float(p.get("b6_tien", B6_TIEN))
    B6_V = float(p.get("b6_v", B6_V))
    B6_NANG_TRUOC = float(p.get("b6_nang_truoc", B6_NANG_TRUOC))
    B6_ARM_MAX = float(p.get("b6_arm_max", B6_ARM_MAX))
    B6_GIU = float(p.get("b6_giu", B6_GIU))
    global B6_MOC, B5_HUONG, B5_QUA, B5_MOC
    B6_MOC = str(p.get("b6_moc", B6_MOC))
    global B6_TIEP, B6_TEN
    B6_TIEP = bool(p.get("b6_tiep", B6_TIEP))
    B6_TEN = str(p.get("b6_ten", B6_TEN))
    global B6_NT, B6_NT_MAX, B6_NT_V
    B6_NT = bool(p.get("b6_nang_thang", B6_NT))
    B6_NT_MAX = float(p.get("b6_nt_max", B6_NT_MAX))
    B6_NT_V = float(p.get("b6_nt_v", B6_NT_V))
    B5_HUONG = str(p.get("b5_huong", B5_HUONG))
    B5_QUA = float(p.get("b5_qua", B5_QUA))
    B5_MOC = str(p.get("b5_moc", B5_MOC))
    global B5_CO, B5_NANG_DOC
    B5_CO = bool(p.get("b5_co", B5_CO))
    B5_NANG_DOC = float(p.get("b5_nang_doc", B5_NANG_DOC))
    global B5_DAY, B5_R1_REL, B5_R1_LIFT, B5_R1_W, B5_R1_DUOI, B5_R1_DUOI_T
    B5_DAY = bool(p.get("b5_day", B5_DAY))
    B5_R1_REL = tuple(float(x) for x in p.get("b5_r1_rel", B5_R1_REL))
    B5_R1_LIFT = float(p.get("b5_r1_lift", B5_R1_LIFT))
    B5_R1_W = tuple(float(x) for x in p.get("b5_r1_w", B5_R1_W))
    B5_R1_DUOI = float(p.get("b5_r1_duoi", B5_R1_DUOI))
    B5_R1_DUOI_T = float(p.get("b5_r1_duoi_t", B5_R1_DUOI_T))
    global B5_R1_VONG, B5_R1_WP_T
    B5_R1_VONG = None if p.get("b5_r1_vong", B5_R1_VONG) is None else float(p.get("b5_r1_vong"))
    B5_R1_WP_T = float(p.get("b5_r1_wp_t", B5_R1_WP_T))
    global B5_CHO_CO, B5_CHO_CO_T, B5_R1_LIFT2
    B5_CHO_CO = bool(p.get("b5_cho_co", B5_CHO_CO))
    B5_CHO_CO_T = float(p.get("b5_cho_co_t", B5_CHO_CO_T))
    B5_R1_LIFT2 = float(p.get("b5_r1_lift2", B5_R1_LIFT2))
    global B5_R1_THEM, B5_R1_ARM_MAX, B5_R1_DMIN
    B5_R1_THEM = float(p.get("b5_r1_them", B5_R1_THEM))
    B5_R1_ARM_MAX = float(p.get("b5_r1_arm_max", B5_R1_ARM_MAX))
    B5_R1_DMIN = float(p.get("b5_r1_dmin", B5_R1_DMIN))
    global B5_SAT, B5_SAT_REL, B5_R1_RUT, B5_R1_RUT_V
    B5_SAT = bool(p.get("b5_sat", B5_SAT))
    B5_SAT_REL = tuple(float(x) for x in p.get("b5_sat_rel", B5_SAT_REL))
    B5_R1_RUT = bool(p.get("b5_r1_rut", B5_R1_RUT))
    B5_R1_RUT_V = float(p.get("b5_r1_rut_v", B5_R1_RUT_V))
    global B5_SAT_TREN, B5_SAT_LIFT_MAX, B5_SAT_DMIN
    B5_SAT_TREN = float(p.get("b5_sat_tren", B5_SAT_TREN))
    B5_SAT_LIFT_MAX = float(p.get("b5_sat_lift_max", B5_SAT_LIFT_MAX))
    B5_SAT_DMIN = float(p.get("b5_sat_dmin", B5_SAT_DMIN))
    global B5_SAT_BEN
    B5_SAT_BEN = float(p.get("b5_sat_ben", B5_SAT_BEN))
    global B5_VONG, B5_VONG_MOC, B5_VONG_R1, B5_VONG_R1_HA, B5_VONG_DICH, B5_VONG_TOL, B5_VONG_DAN, B5_VONG_T
    B5_VONG = bool(p.get("b5_vong", B5_VONG))
    B5_VONG_MOC = str(p.get("b5_vong_moc", B5_VONG_MOC))
    B5_VONG_R1 = str(p.get("b5_vong_r1", B5_VONG_R1))
    B5_VONG_R1_HA = float(p.get("b5_vong_r1_ha", B5_VONG_R1_HA))
    B5_VONG_DICH = tuple(float(x) for x in p.get("b5_vong_dich", B5_VONG_DICH))
    B5_VONG_TOL = float(p.get("b5_vong_tol", B5_VONG_TOL))
    B5_VONG_DAN = float(p.get("b5_vong_dan", B5_VONG_DAN))
    B5_VONG_T = float(p.get("b5_vong_t", B5_VONG_T))
    global B5_DEMO, B5_DM_TRUOC, B5_DM_SAU, B5_DM_LIFT, B5_DM_T, B5_DM_VMAX
    B5_DEMO = bool(p.get("b5_demo", B5_DEMO))
    B5_DM_TRUOC = tuple(float(x) for x in p.get("b5_dm_truoc", B5_DM_TRUOC))
    B5_DM_SAU = tuple(float(x) for x in p.get("b5_dm_sau", B5_DM_SAU))
    B5_DM_LIFT = tuple(float(x) for x in p.get("b5_dm_lift", B5_DM_LIFT))
    B5_DM_T = float(p.get("b5_dm_t", B5_DM_T))
    B5_DM_VMAX = float(p.get("b5_dm_vmax", B5_DM_VMAX))
    global B5_QD, B5_QD_TRUOC, B5_QD_SAU, B5_QD_TREN, B5_QD_SAU_MIN, B5_QD_LIFT, B5_QD_PITCH_MAX
    B5_QD = bool(p.get("b5_qd", B5_QD))
    B5_QD_TRUOC = tuple(float(x) for x in p.get("b5_qd_truoc", B5_QD_TRUOC))
    B5_QD_SAU = tuple(float(x) for x in p.get("b5_qd_sau", B5_QD_SAU))
    B5_QD_TREN = float(p.get("b5_qd_tren", B5_QD_TREN))
    B5_QD_SAU_MIN = float(p.get("b5_qd_sau_min", B5_QD_SAU_MIN))
    B5_QD_LIFT = float(p.get("b5_qd_lift", B5_QD_LIFT))
    B5_QD_PITCH_MAX = float(p.get("b5_qd_pitch_max", B5_QD_PITCH_MAX))
    global B5_QD_T, B5_QD_VMAX, B5_QD_R1_ARM, B5_QD_HA_T
    B5_QD_T = float(p.get("b5_qd_t", B5_QD_T))
    B5_QD_VMAX = float(p.get("b5_qd_vmax", B5_QD_VMAX))
    B5_QD_R1_ARM = float(p.get("b5_qd_r1_arm", B5_QD_R1_ARM))
    B5_QD_HA_T = float(p.get("b5_qd_ha_t", B5_QD_HA_T))
    global B5_QD_QUA_VMAX, B5_QD_QUA_K, B5_QD_QUA_MIN_T
    B5_QD_QUA_MIN_T = float(p.get("b5_qd_qua_min_t", B5_QD_QUA_MIN_T))
    B5_QD_QUA_VMAX = None if p.get("b5_qd_qua_vmax") is None else float(p.get("b5_qd_qua_vmax"))
    B5_QD_QUA_K = float(p.get("b5_qd_qua_k", B5_QD_QUA_K))
    global B5_QD_KET_HA
    B5_QD_KET_HA = None if p.get("b5_qd_ket_ha") is None else float(p.get("b5_qd_ket_ha"))
    global B5_QD_MOC_HA
    B5_QD_MOC_HA = str(p.get("b5_qd_moc_ha", B5_QD_MOC_HA))
    global B5_QD_CHO_CUA, B5_QD_CUA_MAX
    global B5_QD_KET_T
    B5_QD_KET_T = float(p.get("b5_qd_ket_t", B5_QD_KET_T))
    B5_QD_CHO_CUA = bool(p.get("b5_qd_cho_cua", B5_QD_CHO_CUA))
    B5_QD_CUA_MAX = float(p.get("b5_qd_cua_max", B5_QD_CUA_MAX))
    global B5_CK, B5_CK_LIFT, B5_CK_SAU, B5_CK_HA, B5_CK_THU
    B5_CK = bool(p.get("b5_ck", B5_CK))
    global B5_OT, OT_TAY, OT_A, OT_V_DUOI, OT_NANG, OT_V_DI, OT_V_KEO, OT_ARM_RUT
    B5_OT = bool(p.get("b5_ot", B5_OT))
    global B5_TL, TL_K, TL_DE1, TL_HUONG1, TL_VAI_Z, TL_LIFT_DI, TL_R1, TL_R0
    B5_TL = bool(p.get("b5_tl", B5_TL))
    TL_K = float(p.get("tl_k", TL_K))
    TL_DE1 = tuple(float(x) for x in p.get("tl_de1", TL_DE1))
    TL_HUONG1 = tuple(float(x) for x in p.get("tl_huong1", TL_HUONG1))
    TL_LIFT_DI = float(p.get("tl_lift_di", TL_LIFT_DI))
    global TL_SAU, TL_DZ
    TL_SAU = float(p.get("tl_sau", TL_SAU))
    TL_DZ = float(p.get("tl_dz", TL_DZ))
    global TL_KET, TL_R1_KEP
    TL_KET = bool(p.get("tl_ket", TL_KET))
    TL_R1_KEP = float(p.get("tl_r1_kep", TL_R1_KEP))
    global TL_DE_MIN, TL_R1_KET, TL_R0_KET
    TL_DE_MIN = float(p.get("tl_de_min", TL_DE_MIN))
    global TL_ANH
    TL_ANH = tuple(float(x) for x in p.get("tl_anh", TL_ANH))
    global B5_XO, XO_TOL, XO_KET, XO_BUOC, XO_SAU
    B5_XO = bool(p.get("b5_xo", B5_XO))
    XO_TOL = float(p.get("xo_tol", XO_TOL))
    XO_KET = str(p.get("xo_ket", XO_KET))
    XO_BUOC = list(p.get("xo_buoc", XO_BUOC))
    XO_SAU = list(p.get("xo_sau", XO_SAU))
    global XO_VAO
    XO_VAO = list(p.get("xo_vao", XO_VAO))
    global XO_VAO_KET
    XO_VAO_KET = str(p.get("xo_vao_ket", XO_VAO_KET))
    global B6_TAY
    if p.get("b6_tay_chan_doan") is not None and _NGUOI_GOC is None:   # 30/11 CHI CHAN DOAN (KHONG NOP): dat B6_TAY tay (vd so cu policy.py) de thu nguyen nhan
        global B6_TAY
        B6_TAY = [tuple(tuple(float(v) for v in q) for q in r) for r in p["b6_tay_chan_doan"]]
        print(f"[THAM_SO] CHAN DOAN b6_tay_chan_doan -> B6_TAY {B6_TAY}", flush=True)
    if p.get("bu_vai_b6") is not None and _NGUOI_GOC is None:     # 30/11: BU VAI cho huong B6 (muc bu tim bang CHAY THU, nhu xo51a: f,l,dz khung nguoi; vai P doi dau l)
        bv_ = p["bu_vai_b6"]
        bv_ = [list(bv_[0]), list(bv_[1])] if isinstance(bv_[0], (list, tuple)) else [list(bv_), list(bv_)]   # [T, P] rieng hoac 1 bo (P doi dau l)
        a_ = np.radians(NGUOI_42[2])
        fw_ = np.array([np.sin(a_), -np.cos(a_)]); le_ = np.array([np.cos(a_), np.sin(a_)])
        moi_ = []
        for r_, (el_, sh_) in enumerate(B6_TAY):
            df_, dl_, dz_ = (float(x) for x in bv_[r_])
            sg_ = 1.0 if (r_ == 0 or isinstance(p["bu_vai_b6"][0], (list, tuple))) else -1.0
            xy_ = np.array(sh_[:2], float) + df_ * fw_ + sg_ * dl_ * le_
            moi_.append((tuple(el_), (float(xy_[0]), float(xy_[1]), float(sh_[2]) + dz_)))
        B6_TAY = moi_
        print(f"[THAM_SO] bu_vai_b6 {p['bu_vai_b6']} -> B6_TAY vai {[tuple(round(v, 4) for v in q[1]) for q in B6_TAY]}", flush=True)
    TL_R1_KET = [tuple(x) for x in p.get("tl_r1_ket", TL_R1_KET)]
    TL_R0_KET = [(x[0], tuple(x[1])) for x in p.get("tl_r0_ket", TL_R0_KET)]
    global TL_ARM_MAX
    TL_ARM_MAX = float(p.get("tl_arm_max", TL_ARM_MAX))
    global TL_W1, TL_W1_YAW
    TL_W1 = None if p.get("tl_w1") is None else tuple(float(x) for x in p.get("tl_w1"))
    TL_W1_YAW = None if p.get("tl_w1_yaw") is None else [tuple(float(y) for y in x) for x in p.get("tl_w1_yaw")]
    TL_R1 = [tuple(x) for x in p.get("tl_r1", TL_R1)]
    TL_R0 = [(x[0], None if x[1] is None else tuple(x[1])) for x in p.get("tl_r0", TL_R0)]
    OT_TAY = list(p.get("ot_tay", OT_TAY))
    OT_A = tuple(float(x) for x in p.get("ot_a", OT_A))
    OT_V_DUOI = float(p.get("ot_v_duoi", OT_V_DUOI))
    OT_NANG = float(p.get("ot_nang", OT_NANG))
    OT_V_DI = float(p.get("ot_v_di", OT_V_DI))
    OT_V_KEO = float(p.get("ot_v_keo", OT_V_KEO))
    OT_ARM_RUT = float(p.get("ot_arm_rut", OT_ARM_RUT))
    B5_CK_LIFT = float(p.get("b5_ck_lift", B5_CK_LIFT))
    B5_CK_SAU = float(p.get("b5_ck_sau", B5_CK_SAU))
    B5_CK_HA = float(p.get("b5_ck_ha", B5_CK_HA))
    B5_CK_THU = int(p.get("b5_ck_thu", B5_CK_THU))
    global B5_CK_R0, B5_CK_T, B5_CK_QUA_T
    B5_CK_R0 = bool(p.get("b5_ck_r0", B5_CK_R0))
    B5_CK_T = float(p.get("b5_ck_t", B5_CK_T))
    B5_CK_QUA_T = float(p.get("b5_ck_qua_t", B5_CK_QUA_T))
    global B5, B5_R1_LUI, B5_TIEN, B5_LIFT, B5_HA_Z, B5_V, B5_GIU, B5_CHO
    B5 = bool(p.get("b5", B5))
    global GIU_ARM
    GIU_ARM = bool(p.get("giu_arm", GIU_ARM))
    B5_R1_LUI = float(p.get("b5_r1_lui", B5_R1_LUI))
    B5_TIEN = float(p.get("b5_tien", B5_TIEN))
    B5_LIFT = float(p.get("b5_lift", B5_LIFT))
    B5_HA_Z = float(p.get("b5_ha_z", B5_HA_Z))
    B5_V = float(p.get("b5_v", B5_V))
    B5_GIU = float(p.get("b5_giu", B5_GIU))
    B5_CHO = float(p.get("b5_cho", B5_CHO))
    global B2_MOC_DE, B2_HA_TRUOC
    B2_MOC_DE = str(p.get("b2_moc_de", B2_MOC_DE))
    B2_HA_TRUOC = bool(p.get("b2_ha_truoc", B2_HA_TRUOC))
    B2_NGUOI = dict(p.get("b2_nguoi", B2_NGUOI))
    KHE_CHON = bool(p.get("khe_chon", KHE_CHON))
    global NHIN_NGUOI, NHIN_RES_MAX
    NHIN_NGUOI = bool(p.get("nhin_nguoi", NHIN_NGUOI))
    NHIN_RES_MAX = float(p.get("nhin_res_max", NHIN_RES_MAX))
    if p.get("nguoi") is not None:                  # json "nguoi": [x dau, y dau, huong nguoi (do)] -> dat lai MOI vi tri nguoi
        dat_nguoi(*[float(v) for v in p["nguoi"]])
    print(f"[THAM_SO] nap {path}: {json.dumps(p)}", flush=True)
    return p


# ===== VI TRI NGUOI TUONG DOI (14/11) =====
# Moi vi tri nguoi trong policy (dau, vai, khuyu, tay, goi, huong mat) chi phu thuoc 3 so: x dau, y dau, huong nguoi PSI (do).
# Huong: mat nguoi nhin theo fw = (sin PSI, -cos PSI); trai nguoi = (cos PSI, sin PSI); PSI = 0 -> mat nhin -y (giong yaw cua dong [Teleop] spawn).
# Cac hang so ghi cung o tren la gia tri do o SEED 42 (NGUOI_42). dat_nguoi() doi chung bang phep QUAY + DOI cung quanh dau:
#   p_moi = dau_moi + R(PSI - PSI_42) (p_42 - dau_42)   (do cao z giu nguyen - cung nguoi, cung ghe)
# Seed 42 (dat_nguoi(*NGUOI_42)) ra DUNG gia tri cu. Goi SAU apply_params (json "xt_xoay"/"xt_yaw_nguoi" la gia tri seed 42).
NGUOI_42 = (-0.100, 0.509, 20.3)   # 01/12 LUAT: uoc luong CAMERA seed 42 voi mau khung doi xung (cong_cu/khung_nguoi_camera.py)
NHIN_NGUOI = False          # json "nhin_nguoi": true -> DAU episode 2 robot quay tai cho ve phia nguoi, uoc_luong_nguoi(), dat_nguoi(), quay ve, roi SCAN
NHIN_RES_MAX = 0.02         # sai so khop toi da (m) de chap nhan uoc luong
NGUOI = None                # (x dau, y dau, PSI) dang dung; None = chua dat (dung hang so seed 42)
_NGUOI_GOC = None


def nguoi_sang_the_gioi(truoc, trai, nguoi=None):
    """Diem (truoc, trai) m tinh tu DAU nguoi -> toa do the gioi (x, y)."""
    hx, hy, ps = nguoi if nguoi is not None else (NGUOI if NGUOI is not None else NGUOI_42)
    a = np.radians(ps)
    return np.array([hx + truoc * np.sin(a) + trai * np.cos(a), hy - truoc * np.cos(a) + trai * np.sin(a)])


def dat_nguoi(hx, hy, psi_deg):
    global NGUOI, _NGUOI_GOC, B5_DAU, B5_VAI_P, B6_TAY, B2_NGUOI, XT_TAY, XT_YAW_NGUOI, XT_XOAY, PX
    if _NGUOI_GOC is None:                         # luu gia tri seed 42 (lan dau)
        _NGUOI_GOC = dict(B5_DAU=tuple(B5_DAU), B5_VAI_P=tuple(B5_VAI_P), B6_TAY=[tuple(tuple(q) for q in r) for r in B6_TAY],
                          B2_NGUOI=dict(B2_NGUOI), XT_TAY=tuple(XT_TAY), XT_YAW_NGUOI=XT_YAW_NGUOI, XT_XOAY=XT_XOAY, PX=PX)
    G = _NGUOI_GOC
    h0 = np.array(NGUOI_42[:2]); h1 = np.array([hx, hy], dtype=float)
    d = np.radians(psi_deg - NGUOI_42[2]); c, s_ = np.cos(d), np.sin(d)

    def tf(q):                                     # (x, y[, z]) seed 42 -> nguoi moi
        v = np.array(q[:2], dtype=float) - h0
        xy = h1 + np.array([c * v[0] - s_ * v[1], s_ * v[0] + c * v[1]])
        return tuple(float(x) for x in xy) + tuple(float(z) for z in q[2:])

    NGUOI = (float(hx), float(hy), float(psi_deg))
    B5_DAU = (float(hx), float(hy))
    B5_VAI_P = tf(G["B5_VAI_P"])
    B6_TAY = [tuple(tf(q) for q in r) for r in G["B6_TAY"]]
    B2_NGUOI = {k: tf(v) for k, v in G["B2_NGUOI"].items()}
    XT_TAY = tf(G["XT_TAY"])
    XT_YAW_NGUOI = G["XT_YAW_NGUOI"] + (psi_deg - NGUOI_42[2])     # json gd3 dat 21.5 (= PSI seed 42)
    XT_XOAY = G["XT_XOAY"] + (psi_deg - NGUOI_42[2])
    PX = G["PX"] + (hx - NGUOI_42[0])              # PX: x nguoi (KF cu / MANG DI_TOI); chi doi theo x dau
    print(f"[NGUOI] dat dau ({hx:+.3f},{hy:+.3f}) huong {psi_deg:+.1f} do", flush=True)


# ===== UOC LUONG NGUOI BANG CAMERA DAU (14/11) =====
# Camera dau gan CO DINH tren de (do tu du lieu demo: camera_world_from_optical / base_pose_world, khong doi theo lift):
# goc quang hoc o (0.0856, 0, 1.5621) m trong khung de, nhin theo +X de chuc xuong 35 do; noi tai f = 182.8 px, tam (128, 128), anh 256x256.
# Nguoi la VAT CUNG (cung tu the moi seed, chi doi cho + xoay) -> so khop dam diem nguoi (mau den: soc ao/toc/quan, mau da) voi MAU 3D
# MAU_NGUOI (khung nguoi: truoc, trai, z; mm) dung tu seed 42 (2 robot o (+-1.07, -0.14) quay ve nguoi) bang ICP 2D (x, y, huong).
CAM_DAU_R = np.array([[0.0, -0.5736, 0.8192], [-1.0, 0.0, 0.0], [0.0, -0.8192, -0.5736]])
CAM_DAU_T = np.array([0.0856, 0.0, 1.5621])
CAM_DAU_F = 182.80294486
CAM_DAU_IDX = (3, 4)          # chi so camera dau R0, R1 trong obs["rgb"] / obs["depth"]
# 01/12 LUAT: KHUNG mau dat CHI tu camera (mat phang doi xung + tam dinh dau; cong_cu/khung_nguoi_camera.py), quay -1.30 do, goc lech (-1.9,-0.9) cm so khung cu
_MAU_NGUOI_MM = (
    "411,177,1053,386,172,1039,361,171,1015,-23,-44,1073,-9,-50,1076,-30,-41,1064,10,-51,1071,-23,-46,1060,-9,-52,1064,-2,-52,1064,10,-52,1065,23,-51,1065,"
    "-32,-40,1049,10,-53,1059,22,-52,1059,-42,-26,1035,-33,-37,1041,-24,-45,1045,-10,-52,1050,-43,-25,1027,-34,-35,1033,3,-53,1045,9,-53,1045,22,-51,1045,-"
    "27,-39,1028,-19,-44,1032,9,-51,1037,-36,-29,1016,-5,-49,1028,198,139,948,234,148,946,-22,-37,1014,-14,-42,1017,112,130,938,177,138,939,205,143,939,112"
    ",129,930,119,131,930,141,133,931,177,141,930,17,-37,1002,112,129,922,148,136,921,155,139,920,119,134,912,126,135,912,148,145,908,97,132,903,126,142,90"
    "0,96,138,891,474,-187,1095,447,-187,1081,462,-186,1081,448,-187,1075,430,-188,1062,396,-191,1048,402,-188,1041,367,-190,1026,372,-190,1026,341,-190,10"
    "17,374,-188,1019,337,-189,1009,316,-188,1000,338,-188,1002,343,-187,1002,289,-185,982,317,-184,984,268,-181,970,296,-183,974,240,-180,960,245,-180,960"
    ",217,-177,941,171,-179,930,35,-169,901,177,-178,923,189,-176,923,35,-170,894,104,-177,899,141,-176,903,116,-176,893,-37,-133,835,12,-162,862,104,-174,"
    "882,116,-173,883,-20,-145,838,-11,-150,843,-3,-155,847,4,-158,851,12,-162,854,66,-173,869,72,-173,870,109,-170,872,100,-74,798,59,-170,858,90,-171,863"
    ",96,-168,861,88,-90,801,51,-168,848,58,-169,849,71,-170,851,83,-167,850,78,-104,801,83,-99,797,31,-166,836,44,-166,838,65,-113,798,1,-153,814,9,-157,8"
    "18,16,-160,821,23,-163,824,56,-164,829,53,-120,794,42,-162,817,44,-143,803,46,-122,787,89,-98,773,95,-94,770,-27,-132,777,-19,-138,782,-2,-147,791,14,"
    "-154,799,28,-157,803,34,-154,802,34,-130,782,46,-120,776,52,-118,775,71,-110,770,89,-99,765,-5,-141,778,10,-145,783,28,-134,776,33,-127,771,58,-115,76"
    "4,107,-79,741,7,-136,767,26,-130,764,89,-96,744,96,-56,712,-10,-127,747,-2,-129,750,12,-130,753,64,-110,743,70,-106,740,3,-125,739,11,-126,741,31,-123"
    ",741,37,-121,740,2,-119,725,9,-121,728,23,-122,730,103,-57,685,29,-117,717,-2,-112,699,6,-113,702,14,-115,705,21,-115,705,109,-51,651,98,-68,656,18,-1"
    "07,669,25,-108,671,85,-83,656,92,-76,652,79,-89,651,-2,-95,637,59,-101,651,7,-102,634,23,-105,640,16,-106,630,38,-108,634,86,-91,625,31,-111,626,39,-1"
    "10,626,53,-108,627,0,-106,607,8,-109,612,16,-113,606,24,-115,609,74,-106,607,16,-116,598,39,-117,603,54,-115,604,9,-119,580,87,-100,573,24,-123,576,39"
    ",-122,577,53,-119,576,67,-114,574,74,-110,571,9,-129,559,25,-132,554,40,-130,554,54,-126,553,-15,58,1086,-10,61,1081,-8,63,1075,31,60,1072,6,66,1065,-"
    "5,66,1062,16,65,1061,25,64,1056,-5,66,1047,24,64,1049,15,65,1046,86,-21,1029,30,60,1035,83,33,1030,461,-153,1091,493,-153,1096,438,-154,1076,97,17,999"
    ",418,-160,1053,389,-152,1045,383,-151,1043,365,-147,1031,370,-152,1024,364,-150,1022,374,-160,1015,78,-108,920,350,-155,1001,319,-142,993,193,-122,951"
    ",79,-108,911,324,-149,985,226,-125,955,193,-123,943,166,-122,933,139,-120,922,87,-110,905,300,-141,971,200,-126,937,165,-124,923,137,-122,913,111,-119"
    ",903,84,-115,894,64,-102,891,167,-134,912,141,-130,903,107,-124,891,82,-118,883,122,-142,883,107,-136,879,91,-130,874,87,-149,857,84,-140,859,80,-133,"
    "860,77,-124,862,72,-142,844,76,-126,851,74,-117,854,74,-106,858,563,209,1148,453,209,1092,549,232,1141,430,210,1077,435,208,1073,426,204,1060,409,209,"
    "1054,403,209,1051,375,211,1040,193,198,947,91,193,897,404,203,1043,381,208,1034,352,209,1021,231,198,958,88,191,886,357,205,1015,164,191,915,131,190,8"
    "99,45,187,856,30,185,848,304,200,980,77,102,827,158,178,899,82,187,866,69,187,859,27,183,837,316,188,974,73,118,823,65,131,825,59,145,828,71,163,842,7"
    "7,184,854,67,185,849,54,185,842,40,185,835,22,180,825,64,130,815,59,136,815,52,148,816,52,167,825,53,177,830,35,181,823,68,124,806,63,130,805,57,134,8"
    "04,46,144,803,42,160,808,24,174,805,88,103,798,80,114,798,55,133,794,41,141,790,35,145,789,31,152,790,18,161,787,6,162,781,24,147,775,6,153,768,112,13"
    ",751,45,136,772,29,142,766,20,145,763,11,148,759,-5,145,750,61,129,768,44,136,762,27,141,755,5,145,745,90,114,767,84,118,766,76,122,764,14,142,739,23,"
    "139,733,9,139,726,65,124,740,56,127,737,48,130,734,18,136,719,11,132,704,106,68,677,102,75,678,36,123,655,35,123,644,116,56,648,108,70,649,103,76,650,"
    "93,89,651,88,95,651,83,99,650,77,105,649,26,126,630,39,126,628,50,126,624,18,131,607,75,114,623,21,134,599,107,80,614,98,93,615,88,105,616,35,134,598,"
    "47,135,595,27,140,575,445,183,1104,480,177,1098,460,177,1088,430,176,1071,-39,-35,1057,4,-52,1066,358,168,1020,36,-48,1048,25,-49,1033,13,-47,1009,231"
    ",143,956,13,-45,1001,114,142,892,471,-187,1096,494,-193,1100,427,-189,1065,326,-182,986,-40,-132,833,2,-158,855,70,-176,878,101,-170,867,-12,-148,811,"
    "-14,-140,778,7,-143,779,32,-127,764,38,-124,764,-2,-128,746,39,-120,734,92,-66,707,94,-68,682,2,-101,631,67,-97,649,105,-79,596,32,-119,597,40,-118,59"
    "9,81,-103,599,3,-119,577,53,-127,551,-15,67,1064,-2,69,1062,-13,68,1058,0,69,1048,150,-126,959,95,19,971,154,-124,954,124,-119,941,102,-113,932,383,-1"
    "49,1046,356,-142,1035,127,-118,935,104,-113,925,83,-108,908,393,-159,1034,342,-144,1014,224,-124,963,114,-116,912,82,-111,898,251,-130,967,164,-121,92"
    "7,326,-146,991,320,-144,989,293,-135,978,253,-131,960,233,-127,951,203,-126,937,143,-128,907,110,-125,891,85,-123,879,329,-154,984,267,-133,959,126,-1"
    "41,887,91,195,900,227,200,969,37,187,860,370,214,1047,157,195,922,123,192,901,20,184,841,403,213,1060,256,201,972,197,196,937,120,189,891,87,190,872,2"
    "00,189,929,165,184,907,155,184,901,125,184,884,115,184,878,95,186,867,547,229,1137,405,205,1046,326,206,1000,12,177,808,330,202,995,46,147,809,43,162,"
    "812,30,171,808,312,190,973,42,143,796,62,130,795,114,-25,746,114,-15,750,112,-5,752,64,129,769,48,135,761,111,13,748,54,128,735,11,133,709,110,88,747,"
    "92,111,743,85,114,740,78,117,736,49,122,710,53,120,653,63,115,648,117,51,651,79,114,618,108,78,615,99,91,614,91,104,613,63,130,592"
)
MAU_NGUOI = np.array([int(v) for v in "".join(_MAU_NGUOI_MM).strip(",").split(",")], dtype=float).reshape(-1, 3) / 1000.0


def _yaw_q(q):
    w, x, y, z = [float(v) for v in q[:4]]
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def diem_nguoi_cam_dau(rgb, dep, bp):
    """1 camera dau: diem anh co mau NGUOI (den: max<75, lech mau<25; da) va do sau hop le -> toa do the gioi (N, 3), chi lay 0.55 < z < 1.4."""
    rgb = np.asarray(rgb)[..., :3]; dep = np.asarray(dep, dtype=float).reshape(rgb.shape[:2])
    hh, ww = dep.shape
    v, u = np.mgrid[0:hh, 0:ww]; ok = dep > 0.05
    d = dep[ok]; col = rgb[ok].astype(np.int16)
    P = np.stack([(u[ok] - ww / 2) / CAM_DAU_F * d, (v[ok] - hh / 2) / CAM_DAU_F * d, d], -1)
    pb = P @ CAM_DAU_R.T + CAM_DAU_T
    a = _yaw_q(np.asarray(bp, dtype=float)[3:7]); ca, sa = np.cos(a), np.sin(a)
    W = np.stack([bp[0] + ca * pb[:, 0] - sa * pb[:, 1], bp[1] + sa * pb[:, 0] + ca * pb[:, 1], bp[2] + pb[:, 2]], -1)
    mx, mn = col.max(1), col.min(1)
    den = (mx < 75) & (mx - mn < 25)
    da = (col[:, 0] > 150) & (col[:, 0] > col[:, 2] + 25) & (col[:, 1] > col[:, 2])
    m = (den | da) & (W[:, 2] > 0.55) & (W[:, 2] < 1.4)
    return W[m]


def diem_cam_dau(rgb, dep, bp):
    """24/11: 1 camera dau -> (W (N,3) toa do the gioi, col (N,3) mau, uv (N,2) diem anh) cho moi diem anh co do sau hop le."""
    rgb = np.asarray(rgb)[..., :3]; dep = np.asarray(dep, dtype=float).reshape(rgb.shape[:2])
    hh, ww = dep.shape
    v, u = np.mgrid[0:hh, 0:ww]; ok = dep > 0.05
    d = dep[ok]; col = rgb[ok].astype(np.int16)
    P = np.stack([(u[ok] - ww / 2) / CAM_DAU_F * d, (v[ok] - hh / 2) / CAM_DAU_F * d, d], -1)
    pb = P @ CAM_DAU_R.T + CAM_DAU_T
    a = _yaw_q(np.asarray(bp, dtype=float)[3:7]); ca, sa = np.cos(a), np.sin(a)
    W = np.stack([bp[0] + ca * pb[:, 0] - sa * pb[:, 1], bp[1] + sa * pb[:, 0] + ca * pb[:, 1], bp[2] + pb[:, 2]], -1)
    return W, col, np.stack([u[ok], v[ok]], -1)


def tim_vai(obs, P, R=0.20, mau="vai", cams=(3, 4), z_min=None, huong=None):
    """26/11 TIM VAI BANG CAMERA DAU (RGB + depth, CAM_DAU_* da hieu chinh): diem vai (xanh/vang, hoac chi vang = gau/co ao)
    gan diem du kien P nhat trong ban kinh R (m). Tra (Q, n) - Q = diem vai gan P nhat (the gioi) hoac None, n = so diem vai trong vung."""
    P = np.asarray(P, float); best, bd, n = None, 1e9, 0
    for k in cams:
        try:
            W, col, _ = diem_cam_dau(obs["rgb"][k], obs["depth"][k], obs["base_pose_world"][k - 3])
        except Exception:
            continue
        r_, g_, b_ = col[:, 0], col[:, 1], col[:, 2]
        vang = (r_ > 170) & (g_ > 170) & (b_ < 110)
        m = vang if mau == "vang" else (vang | ((b_ > r_ + 60) & (b_ > g_ + 60)))
        d = np.linalg.norm(W - P, axis=1)
        m = m & (d < R)
        if z_min is not None:
            m = m & (W[:, 2] > z_min)
        n += int(m.sum())
        if m.any():
            if huong is not None:              # 26/11: chon diem XA NHAT theo huong (vd suon gau ao ve phia robot)
                hp_ = (W - P) @ np.asarray(huong, float)
                i = int(np.argmax(np.where(m, hp_, -1e9))); sc_ = -float(hp_[i])
            else:
                i = int(np.argmin(np.where(m, d, 1e9))); sc_ = float(d[i])
            if sc_ < bd:
                bd, best = sc_, W[i].copy()
    return best, n


def vai_quanh_kep(obs, G, r=0.035, cams=(3, 4)):
    """26/11: so diem vai (xanh/vang) camera DAU nam trong ban kinh r quanh dau ngon kep G (the gioi). Giu vai -> vai di theo kep."""
    G = np.asarray(G, float); n = 0
    for k in cams:
        try:
            W, col, _ = diem_cam_dau(obs["rgb"][k], obs["depth"][k], obs["base_pose_world"][k - 3])
        except Exception:
            continue
        r_, g_, b_ = col[:, 0], col[:, 1], col[:, 2]
        m = ((r_ > 170) & (g_ > 170) & (b_ < 110)) | ((b_ > r_ + 60) & (b_ > g_ + 60))
        n += int((m & (np.linalg.norm(W - G, axis=1) < r)).sum())
    return n


def da_quanh_dau(obs, H, r=0.13, cams=(3, 4)):
    """26/11: so diem DA (mat/co lo ra) camera DAU trong ban kinh r quanh tam dau H. Ao trum kin dau -> it da; ao vat sau gay -> mat lo, nhieu da."""
    H = np.asarray(H, float); n = 0
    for k in cams:
        try:
            W, col, _ = diem_cam_dau(obs["rgb"][k], obs["depth"][k], obs["base_pose_world"][k - 3])
        except Exception:
            continue
        r_, g_, b_ = col[:, 0], col[:, 1], col[:, 2]
        da = (r_ > 150) & (r_ > b_ + 25) & (g_ > b_) & ~((r_ > 170) & (g_ > 170) & (b_ < 110))
        n += int((da & (np.linalg.norm(W - H, axis=1) < r)).sum())
    return n


def do_sau_tay(obs, S, T, r=0.08, cams=(3, 4)):
    """26/11 DO SAU TAY AO bang camera DAU: diem vai XANH nam trong ban kinh r quanh doan VAI S -> DAU NGON T (the gioi);
    s = khoang cach doc canh tay tinh tu vai. Mep ong tay ~ s lon nhat con vai (phan vi 95). Tra (s_mep, so diem, dai tay)."""
    S = np.asarray(S, float); T = np.asarray(T, float); L = float(np.linalg.norm(T - S)); u = (T - S) / max(L, 1e-6)
    ss = []
    for k in cams:
        try:
            W, col, _ = diem_cam_dau(obs["rgb"][k], obs["depth"][k], obs["base_pose_world"][k - 3])
        except Exception:
            continue
        r_, g_, b_ = col[:, 0], col[:, 1], col[:, 2]
        xanh = (b_ > r_ + 60) & (b_ > g_ + 60)
        rel = W - S; sd = rel @ u; ng = np.linalg.norm(rel - np.outer(sd, u), axis=1)
        m = xanh & (ng < r) & (sd > 0.05) & (sd < L + 0.02)
        ss.append(sd[m])
    sa = np.concatenate(ss) if ss else np.zeros(0)
    if sa.size < 15:
        return None, int(sa.size), L
    return float(np.percentile(sa, 95)), int(sa.size), L


def vai_giua_ngon(img):
    """26/11: so diem anh vai (xanh/vang) o dai ngay duoi 2 dau ngon tren camera CO TAY (giu ao: R0 ~1500, R1 ~565; trong: 0-255)."""
    wb, wy = masks(img)
    return int((wb | wy)[138:175, 60:196].sum())


def nhin_cua_tay(obs, tip, elb, s_co, cams=(4, 3)):
    """24/11 PHAN HOI CAMERA (chi RGB + depth camera DAU, tham so CAM_DAU_* da hieu chinh): BAN TAY DA RA KHOI ONG TAY CHUA.
    (Ong tay KHONG co vien vang - vang chi o gau va co chu V.) Dieu kien = dieu kien cham: BAN TAY (mau DA) LO RA o dau vai XANH, cuoi cang tay.
    Truc u = dau ngon -> khuyu (uoc luong nguoi bang camera); s = khoang cach doc truc tu dau ngon; s_co = vi tri co tay.
    - da_tay: diem DA lech truc < 7 cm, s trong [-0.06, s_co + 0.02] (ban tay)
    - xanh_co: diem XANH (vai) lech truc < 9 cm, s trong [s_co - 0.01, s_co + 0.15] (vai bao quanh co tay / cang tay)
    - ke: diem da nam SAT MEP vung xanh tren anh (trong 4 px co diem xanh)
    qua = da_tay >= 25 va xanh_co >= 40 va ke >= 8 va trung vi s(da) < s_co (ban tay lo ra truoc mep vai).
    Tra dict(n_da, n_xanh, n_ke, s_da, qua, khung) - khung: (cam, hop vung xanh, hop vung da, diem da, diem xanh) de ve debug."""
    tip = np.asarray(tip, float); elb = np.asarray(elb, float)
    L = float(np.linalg.norm(elb - tip)); u = (elb - tip) / max(L, 1e-6)
    n_da = n_x = n_ke = 0; s_da = []; khung = []
    for k in cams:
        W, col, uv = diem_cam_dau(obs["rgb"][k], obs["depth"][k], obs["base_pose_world"][k - 3])
        r_, g_, b_ = col[:, 0], col[:, 1], col[:, 2]
        xanh = (b_ > r_ + 60) & (b_ > g_ + 60)
        da = (r_ > 150) & (r_ > b_ + 25) & (g_ > b_) & ~((r_ > 170) & (g_ > 170) & (b_ < 110))
        rel = W - tip; sd = rel @ u; ng = np.linalg.norm(rel - np.outer(sd, u), axis=1)
        m_da = da & (ng < 0.07) & (sd > -0.06) & (sd < s_co + 0.02)
        m_x = xanh & (ng < 0.09) & (sd > s_co - 0.01) & (sd < s_co + 0.15)
        uv_d, uv_x = uv[m_da], uv[m_x]
        ke = 0
        uv_xa = uv[xanh]                                   # 24/11: sat mep BAT KY vai xanh nao tren anh (khong chi vung quanh co tay)
        if len(uv_d) and len(uv_xa):
            hh, ww = np.asarray(obs["rgb"][k]).shape[:2]
            mx = np.zeros((hh, ww), bool); mx[uv_xa[:, 1], uv_xa[:, 0]] = True
            dl = np.zeros_like(mx)
            for dy in range(-4, 5):
                for dx in range(-4, 5):
                    dl |= np.roll(np.roll(mx, dy, 0), dx, 1)
            ke = int(dl[uv_d[:, 1], uv_d[:, 0]].sum())
        n_da += int(m_da.sum()); n_x += int(m_x.sum()); n_ke += ke; s_da.extend(sd[m_da].tolist())
        hop = lambda q: None if len(q) == 0 else (int(q[:, 0].min()), int(q[:, 1].min()), int(q[:, 0].max()), int(q[:, 1].max()))
        khung.append((k, hop(uv_x), hop(uv_d), uv_d, uv_x))
    sm = float(np.median(s_da)) if s_da else None
    qua = bool(n_da >= 25 and n_x >= 40 and n_ke >= 8 and sm is not None and sm < s_co)
    return dict(n_da=n_da, n_xanh=n_x, n_ke=n_ke, s_da=sm, qua=qua, khung=khung)


def ve_nhin_cua(obs, kq, path, chu=""):
    """24/11 debug: anh camera dau R1 | R0; to XANH DUONG NHAT diem vai quanh co tay + KHUNG XANH DUONG, to XANH LA diem da ban tay
    + KHUNG XANH LA, diem da sat mep vai thi khung DO quanh ca 2."""
    tiles = []
    for (k, hx, hd, uv_d, uv_x) in kq.get("khung", []):
        im = np.asarray(obs["rgb"][k])[..., :3].astype(np.uint8).copy()
        if len(uv_x):
            im[uv_x[:, 1], uv_x[:, 0]] = (90, 170, 255)
        if len(uv_d):
            im[uv_d[:, 1], uv_d[:, 0]] = (0, 255, 0)
        for hop, c in ((hx, (0, 80, 255)), (hd, (0, 200, 0))):
            if hop is None:
                continue
            x0, y0, x1, y1 = hop
            im[y0, x0:x1 + 1] = c; im[y1, x0:x1 + 1] = c; im[y0:y1 + 1, x0] = c; im[y0:y1 + 1, x1] = c
        if kq.get("qua"):
            im[:3, :] = (255, 0, 0); im[-3:, :] = (255, 0, 0); im[:, :3] = (255, 0, 0); im[:, -3:] = (255, 0, 0)
        tiles.append(im)
    if tiles:
        save_png(path, np.concatenate(tiles, 1))


def do_cao_ban(dep, bp, z_min=0.45, z_max=0.70):
    """Camera dau 1 robot: diem do sau -> the gioi; mat ban = do cao nhieu diem nhat (o 5 mm) trong [z_min, z_max], cach de 0.4 - 2.5 m.
    Tra z (m) hoac None neu qua it diem."""
    dep = np.asarray(dep, dtype=float); dep = dep.reshape(dep.shape[:2])
    hh, ww = dep.shape
    v, u = np.mgrid[0:hh, 0:ww]; ok = np.isfinite(dep) & (dep > 0.05)
    d = dep[ok]
    P = np.stack([(u[ok] - ww / 2) / CAM_DAU_F * d, (v[ok] - hh / 2) / CAM_DAU_F * d, d], -1)
    pb = P @ CAM_DAU_R.T + CAM_DAU_T
    z = np.asarray(bp, dtype=float)[2] + pb[:, 2]
    r = np.hypot(pb[:, 0], pb[:, 1])
    z = z[(z > z_min) & (z < z_max) & (r > 0.4) & (r < 2.5)]
    if len(z) < 300:
        return None
    h, e = np.histogram(z, bins=np.arange(z_min, z_max + 0.005, 0.005))
    i = int(h.argmax())
    m = (z >= e[max(i - 1, 0)]) & (z < e[min(i + 2, len(e) - 1)])
    return float(np.median(z[m]))


def _nguoi_the_gioi(L, h):
    ps = np.radians(h[2]); fw = np.array([np.sin(ps), -np.cos(ps)]); le = np.array([np.cos(ps), np.sin(ps)])
    return np.concatenate([h[:2] + L[:, :1] * fw + L[:, 1:2] * le, L[:, 2:]], 1)


def uoc_luong_nguoi(obs, h0=(0.0, 0.46), yaw0=(-30.0, -15.0, 0.0, 15.0, 30.0), vong=40, cat=0.06):
    """CHI dung camera dau 2 robot (rgb + depth) + base_pose_world. Tra (x dau, y dau, huong PSI do, sai so khop m, so diem) hoac None.
    Dau = khop dau (giong B5_DAU); huong PSI giong dat_nguoi (mat nhin (sin PSI, -cos PSI)). Can ca 2 robot dang nhin ve phia nguoi."""
    rgb = np.asarray(obs["rgb"]); dep = np.asarray(obs["depth"]); BP = np.asarray(obs["base_pose_world"], dtype=float).reshape(2, 7)
    P = np.concatenate([diem_nguoi_cam_dau(rgb[c], dep[c], BP[r]) for r, c in enumerate(CAM_DAU_IDX)])
    if len(P) < 150:
        return None
    k = np.floor(P / 0.01).astype(int); _, iu = np.unique(k, axis=0, return_index=True); P = P[np.sort(iu)]   # gop o 1 cm
    best = None
    for y0 in yaw0:
        h = np.array([h0[0], h0[1], y0], dtype=float)
        for it in range(vong):
            Tw = _nguoi_the_gioi(MAU_NGUOI, h)
            d2 = ((P[:, None, :] - Tw[None, :, :]) ** 2).sum(-1); i = d2.argmin(1); d = np.sqrt(d2[np.arange(len(P)), i])
            m = d < (max(cat, np.percentile(d, 70)) if it < 5 else cat)
            if m.sum() < 30:
                break
            A, B = P[m, :2], Tw[i[m], :2]
            ca_, cb_ = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((B - cb_).T @ (A - ca_))
            Rm = Vt.T @ U.T
            if np.linalg.det(Rm) < 0:
                Vt[1] *= -1; Rm = Vt.T @ U.T
            th = float(np.arctan2(Rm[1, 0], Rm[0, 0])); t_ = ca_ - Rm @ cb_
            hn = Rm @ h[:2] + t_
            buoc = float(np.hypot(*(hn - h[:2])))
            h = np.array([hn[0], hn[1], h[2] + np.degrees(th)])
            if abs(th) < 1e-5 and buoc < 1e-5:
                break
        res = float(np.median(d[m])) if m.sum() else 1.0
        if best is None or res < best[1]:
            best = (h, res)
    h, res = best
    return float(h[0]), float(h[1]), float(h[2]), res, int(len(P))


TAY_Z = {"ngon": (1.1485, 1.135), "khuyu": (0.9103, 0.9147)}   # 03/12: do cao dau ngon / khuyu (T, P) do bang CAMERA (docs/diem_nguoi_camera.json)


# 03/12 SONG TAY: do cao song tay (dinh mat tren tay) so voi dau ngon, theo khoang cach NGANG s (m) tu dau ngon ve vai.
# Do bang DEPTH camera TONG QUAN (camera gan theo nguoi -> giong moi seed; cong_cu/tay_nguoi.py do_tay, trung binh 2 tay).
SONG_S = (0.0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.55, 0.60)
SONG_DZ = (0.0, -0.018, -0.041, -0.066, -0.090, -0.116, -0.142, -0.162, -0.178, -0.187, -0.198, -0.214, -0.256)


def diem_song_tay(ben, q):
    """03/12 DICH THEO SONG TAY (y tuong 'thread' doc tay, tu viet): q = (s, ra_ngoai, cao) m. s = khoang cach NGANG tu dau ngon ve phia khuyu/vai
    (am = truoc dau ngon), ra_ngoai = ngang ve phia XA tay kia, cao = so voi SONG TAY tai s (0 = sat mat tren tay). Diem co the tu camera (B2_NGUOI + TAY_Z)."""
    i_ = 0 if ben == "T" else 1; kh_ = "P" if ben == "T" else "T"
    a0 = np.array([*B2_NGUOI["ngon " + ben][:2], TAY_Z["ngon"][i_]])
    uh = np.asarray(B2_NGUOI["khuyu " + ben][:2], float) - a0[:2]; uh = uh / np.linalg.norm(uh)
    ra = np.array([-uh[1], uh[0]])
    if (np.asarray(B2_NGUOI["ngon " + ben][:2]) - np.asarray(B2_NGUOI["ngon " + kh_][:2])) @ ra < 0:
        ra = -ra
    s = float(q[0])
    dz = float(np.interp(max(s, 0.0), SONG_S, SONG_DZ))
    return np.array([a0[0] + s * uh[0] + float(q[1]) * ra[0], a0[1] + s * uh[1] + float(q[1]) * ra[1], a0[2] + dz + float(q[2])])


def diem_theo_tay(ben, q):
    """03/12 DICH "THEO TAY" (tu lan TOT seed 43): q = (doc, ra_ngoai, cao) m so voi DAU NGON tay ben 'T'/'P' (camera: B2_NGUOI + TAY_Z).
    doc: doc truc 3D dau ngon -> khuyu (keo dai qua khuyu neu > dai cang tay); ra_ngoai: ngang, ve phia XA tay kia; cao: cong them theo z."""
    i_ = 0 if ben == "T" else 1; kh_ = "P" if ben == "T" else "T"
    a0 = np.array([*B2_NGUOI["ngon " + ben][:2], TAY_Z["ngon"][i_]]); a1 = np.array([*B2_NGUOI["khuyu " + ben][:2], TAY_Z["khuyu"][i_]])
    u = (a1 - a0) / np.linalg.norm(a1 - a0); uh = np.array([u[0], u[1], 0.0]); uh /= np.linalg.norm(uh)
    ra = np.array([-uh[1], uh[0], 0.0])
    if (np.asarray(B2_NGUOI["ngon " + ben][:2]) - np.asarray(B2_NGUOI["ngon " + kh_][:2])) @ ra[:2] < 0:
        ra = -ra
    return a0 + float(q[0]) * u + float(q[1]) * ra + np.array([0.0, 0.0, float(q[2])])


def vai_tren_tay(obs, ben, R=0.06):
    """03/12 'AO PHU LEN TAY': so diem vai (xanh/vang) 2 camera DAU nam TREN doan dau ngon -> khuyu (ben 'T'/'P', diem co the tu camera,
    B2_NGUOI) trong ong ban kinh R. Do offline (xo64/65/67): tay TRONG ao <= 121, ao PHU len tay 10/16 lan >= 300."""
    try:
        rgb = np.asarray(obs["rgb"]); dep = np.asarray(obs["depth"]); BP_ = np.asarray(obs["base_pose_world"], dtype=float).reshape(2, 7)
        i_ = 0 if ben == "T" else 1
        a0 = np.array([*B2_NGUOI["ngon " + ben][:2], TAY_Z["ngon"][i_]]); a1 = np.array([*B2_NGUOI["khuyu " + ben][:2], TAY_Z["khuyu"][i_]])
        u = a1 - a0; L = float(np.linalg.norm(u)); u = u / L; n = 0
        for r, c in enumerate(CAM_DAU_IDX):
            W, col, _ = diem_cam_dau(rgb[c], dep[c][..., 0] if dep[c].ndim == 3 else dep[c], BP_[r])
            R_, G_, B_ = col[:, 0], col[:, 1], col[:, 2]
            m = ((B_ > 120) & (B_ > R_ + 60) & (B_ > G_ + 60)) | ((R_ > 150) & (G_ > 130) & (B_ < 90))
            V = W[m]; t_ = (V - a0) @ u; d_ = V - (a0 + np.outer(np.clip(t_, 0, L), u))
            n += int(((t_ > 0) & (t_ < L) & (np.linalg.norm(d_, axis=1) < R) & (d_[:, 2] > 0.02)).sum())
        return n
    except Exception as e_:
        print(f"[PHU] loi {e_!r}", flush=True)
        return -1


def vai_tren_kep(obs, G, R=0.06):
    """03/12 (y 'held_adj', tu viet): mep TREN cua vai dang cam = phan vi 90 do cao diem vai (xanh/vang, 2 camera DAU) trong ong dung
    ban kinh R quanh dau ngon kep G, tra ve (z_mep - z_kep) m; khong thay -> None. Offline xo71: +0.021..+0.029."""
    try:
        rgb = np.asarray(obs["rgb"]); dep = np.asarray(obs["depth"]); BP_ = np.asarray(obs["base_pose_world"], dtype=float).reshape(2, 7)
        Z = []
        for r, c in enumerate(CAM_DAU_IDX):
            W, col, _ = diem_cam_dau(rgb[c], dep[c][..., 0] if dep[c].ndim == 3 else dep[c], BP_[r])
            R_, G_, B_ = col[:, 0], col[:, 1], col[:, 2]
            m = ((B_ > 120) & (B_ > R_ + 60) & (B_ > G_ + 60)) | ((R_ > 150) & (G_ > 130) & (B_ < 90))
            V = W[m]; dh = np.hypot(V[:, 0] - G[0], V[:, 1] - G[1])
            Z.extend(V[(dh < R) & (V[:, 2] > G[2] - 0.15) & (V[:, 2] < G[2] + 0.25), 2].tolist())
        return None if len(Z) < 30 else float(np.percentile(Z, 90) - G[2])
    except Exception as e_:
        print(f"[MEP] loi {e_!r}", flush=True)
        return None


def nhan_song_tay(obs, ben, S=tuple(np.arange(-0.02, 0.161, 0.02)), lech=(-0.025, 0.0, 0.025), tol=0.04):
    """03/12 NHAN DOC SONG TAY (camera DAU, diem tay tu camera B2_NGUOI/TAY_Z): chieu diem song tay vao 2 camera dau, so depth + mau.
    Moi s (m, tu dau ngon ve vai) 1 ky tu: p vai sat mat tay, o HO (da/ao soc), T vai PHIA TREN, c bi che, . khong thay (lay nhan tot nhat)."""
    try:
        rgb = np.asarray(obs["rgb"]); dep = np.asarray(obs["depth"]); BP_ = np.asarray(obs["base_pose_world"], dtype=float).reshape(2, 7)
        hang = {".": 0, "c": 1, "T": 2, "o": 3, "p": 4}
        out = ""
        for s in S:
            Q0 = diem_song_tay(ben, (s, 0.0, 0.0)); ra = (diem_song_tay(ben, (s, 0.01, 0.0)) - Q0) / 0.01
            best = "."
            for l in lech:
                Q = Q0 + l * ra
                for r, c in enumerate(CAM_DAU_IDX):
                    a_ = _yaw_q(BP_[r, 3:7]); ca_, sa_ = np.cos(a_), np.sin(a_)
                    d = Q - BP_[r, :3]; pb = np.array([ca_ * d[0] + sa_ * d[1], -sa_ * d[0] + ca_ * d[1], d[2]])
                    pc = CAM_DAU_R.T @ (pb - CAM_DAU_T)
                    if pc[2] < 0.05:
                        continue
                    u = int(pc[0] / pc[2] * CAM_DAU_F + 128); v = int(pc[1] / pc[2] * CAM_DAU_F + 128)
                    if not (0 <= u < 256 and 0 <= v < 256):
                        continue
                    dd = float(dep[c][v, u, 0] if dep[c].ndim == 3 else dep[c][v, u]); col = rgb[c][v, u, :3].astype(int)
                    vai = (col[2] > 120 and col[2] > col[0] + 60 and col[2] > col[1] + 60) or (col[0] > 150 and col[1] > 130 and col[2] < 90)
                    if dd <= 0.05:
                        lb = "."
                    elif abs(dd - pc[2]) < tol:
                        lb = "p" if vai else "o"
                    elif dd < pc[2] - tol:
                        lb = "T" if vai else "c"
                    else:
                        lb = "."
                    if hang[lb] > hang[best]:
                        best = lb
            out += best
        return out
    except Exception as e_:
        print(f"[KIEM TAY] loi {e_!r}", flush=True)
        return ""


def set_wrist(r, wy, wp, wr):
    global RECIPES
    L = list(RECIPES[r])
    L[0] = (LOW[0], LOW[1], wy, wp, wr)
    RECIPES = tuple(tuple(L) if i == r else RECIPES[i] for i in range(2))


# lan 7 & 9 (2/11): robot_1 giu duoc ao khi co tay xoay wr ~ +0.8 rad (nghieng ~45 do, giong anh cua thay)
set_wrist(1, 0.0, 0.83, 0.0)
set_wrist(0, 0.0, 0.83, 0.0)       # robot_0 o phia doi dien -> xoay nguoc chieu (dang kiem tra)


def lam_sach_obs(obs):
    """Gia tri NaN/Inf trong quan sat (vd depth tren may khac) -> 0 va danh dau khong hop le. Quan sat sach thi tra ve nguyen ban."""
    ban = None
    for k in ("depth", "joint_position", "base_pose_world", "fingertip_position_base", "simulation_time_s"):
        if k not in obs:
            continue
        v = np.asarray(obs[k])
        if v.dtype.kind == "f" and not np.isfinite(v).all():
            ban = dict(obs) if ban is None else ban
            ban[k] = np.nan_to_num(v, nan=0.0, posinf=0.0, neginf=0.0)
            if k == "depth" and "depth_valid" in obs:
                ban["depth_valid"] = np.asarray(obs["depth_valid"]) & np.isfinite(v)
    return obs if ban is None else ban


def load_policy(checkpoint, observation_space, action_space):
    apply_params(checkpoint)
    class Policy:
        def __init__(self):
            self.reset()

        def reset(self):
            self.__dict__.clear()                     # seed moi: xoa HET trang thai seed truoc (nhin_pha, b2c_ref, ...)
            self.arms = [Arm(0), Arm(1)]
            self.mode, self.t_mode = "SCAN", 0.0
            self.first, self.p0, self.d = True, None, 1
            self.ki, self.t_kf = 0, 0.0
            self.stuck, self.blocked = [None, None], [False, False]
            self.fallen = False
            self.nga_r = set()
            self.S0 = 0.40
            self.wcur = [None, None]
            self.events, self.snap_t, self.dir = [], -1e9, None
            self.vid_t, self.vn, self.vinfo = -1e9, 0, []
            self.el = 0.0
            self.kq_done = False
            self.giai_doan, self.t_gd = None, 0.0     # GAP / MANG / CHUAN_BI / MAC / XONG (xem GIAI_DOAN)
            self.w_mang = None                        # goc co tay giu suot MANG moi (None = chua vao MANG moi)
            self.giu_P = None                         # vi tri 2 de giu yen trong GIU (MANG moi)
            self.moc_can = None                       # ten diem luu dang cho chay_moc.py luu (LUU_MOC)
            self.vao_lai = False                      # chay_moc.py dat True sau khi nap moc -> vao lai buoc dang lam

        def set_mode(self, m, t):
            self.mode, self.t_mode = m, t
            print(f"[PAIR] >>> {m} t={t:.1f}", flush=True)
            self.events.append(f"PAIR_{m}")

        def tinh_giai_doan(self):
            """Giai doan hien tai suy ra tu mode + buoc KF (chi doc, khong doi gi)."""
            if self.mode in ("SCAN", "GRASP", "SOLO"):
                return "GAP"
            if self.mode == "MANG":
                return "MANG"
            if self.mode == "DRESS":
                if self.ki < KF_I_CHUAN_BI:
                    return "MANG"
                return "CHUAN_BI" if self.ki < KF_I_MAC else "MAC"
            if self.mode in ("RELEASE", "DONE"):
                return "XONG"
            if self.mode == "XO_TAY":
                return "MAC"
            return self.giai_doan or "GAP"          # GIU (dress_steps): giu giai doan dang lam do

        # ---------------- MANG moi (xem MANG_BUOC) ----------------
        def cach_dau(self, gxy, gz):
            """Khoang cach kep -> DAU nguoi (doan thang dung tu khop dau B5_DAU_Z toi dinh dau uoc luong, tai B5_DAU). TAM THOI seed 42."""
            dz_ = float(np.clip(gz, B5_DAU_Z, B5_DAU_Z + B5_DAU_CAO)) - gz
            return float(np.hypot(float(np.hypot(*(np.asarray(gxy[:2], dtype=float) - np.array(B5_DAU, dtype=float)))), dz_))

        def mo_ta_kep(self, gxy, gz, fw_, ng_):
            """Kep so voi dau (truoc/trai) va so voi VAI PHAI (sau vai bao nhieu, cao hon vai bao nhieu). TAM THOI seed 42."""
            dh_ = np.asarray(gxy[:2], dtype=float) - np.array(B5_DAU, dtype=float)
            dv_ = np.asarray(gxy[:2], dtype=float) - np.array(B5_VAI_P[:2], dtype=float)
            return (f"kep0 ({gxy[0]:.3f},{gxy[1]:.3f}) z {gz:.3f} | so dau truoc {float(dh_ @ fw_):+.3f} trai {float(dh_ @ ng_):+.3f} cach {self.cach_dau(gxy, gz):.3f} "
                    f"| SAU vai P {-float(dv_ @ fw_):+.3f} cao hon vai {gz - B5_VAI_P[2]:+.3f}")

        def goc_lech_kep(self, g):
            """Goc (do) duong noi kep R0 -> R1 LECH so voi duong noi ban tay TRAI -> PHAI nguoi (huong XT_YAW_NGUOI + 180).
            Quay ca khoi -goc_lech thi 2 duong song song."""
            cur_ = np.arctan2(g[1][1] - g[0][1], g[1][0] - g[0][0])
            return float(np.degrees(wrap(cur_ - (np.radians(XT_YAW_NGUOI) + np.pi))))

        def kep_the_gioi(self, BP, yaw, arm):
            """Vi tri 2 kep (giua 2 dau ngon) trong toa do the gioi; khong co fingertip thi uoc theo arm + C_GRIP."""
            g = []
            for r in (0, 1):
                A = self.arms[r]
                c, s = np.cos(yaw[r]), np.sin(yaw[r])
                if getattr(A, "ftx", None) is not None:
                    g.append(BP[r, :2] + np.array([c * A.ftx - s * A.fty, s * A.ftx + c * A.fty]))
                else:
                    g.append(BP[r, :2] + (arm[r] + C_GRIP) * np.array([c, s]))
            return g

        def bat_dau_mang(self, t, BP, yaw, JP, arm):
            self.mb, self.t_mang0 = 0, t                  # buoc trong self.ds
            self.y_gap = float(BP[:, 1].mean())           # y 2 de luc gap xong (ban) -> goc cho lan / dich
            print(f"[MANG] y de luc gap {self.y_gap:+.3f} -> lan {self.y_gap + LAT_LAN_DY:+.3f} dich {self.y_gap + LAT_DICH_DY:+.3f}", flush=True)
            ds = list(MANG_BUOC_LAT if LAT_KEP else MANG_BUOC)
            if MANG_TRANH is not None and "LUI" in [b[0] for b in ds]:
                ds.insert([b[0] for b in ds].index("LUI") + 1, ("TRANH", 30))
            if MO_KHE:
                ten_ds = [b[0] for b in ds]
                i = ten_ds.index(KHE_SAU if KHE_SAU in ten_ds else ("LAT1" if LAT_KEP else "XOAY")) + 1
                ds.insert(i, ("MO_KHE", 240))
                if KHE_DUNG:
                    ds = ds[:i + 1]
            self.ds = tuple(ds)
            self.w_mang = [np.array(JP[r, 8:11], dtype=float) for r in (0, 1)]   # co tay giu nguyen goc luc gap
            self.arm_mang = [float(arm[0]), float(arm[1])]
            g = self.kep_the_gioi(BP, yaw, arm)
            self.kep_dau = float(np.hypot(*(g[0] - g[1])))
            print(f"[MANG] bat dau: 2 kep cach nhau {self.kep_dau:.3f} m, de R0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) yaw {np.degrees(yaw[0]):.0f}"
                  f" | R1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) yaw {np.degrees(yaw[1]):.0f} | co tay r0={np.round(self.w_mang[0], 2)} r1={np.round(self.w_mang[1], 2)}",
                  flush=True)
            self.luu_moc("moc_gap_xong")
            self.vao_buoc_mang(t, BP, yaw, arm)

        def luu_moc(self, ten):
            """Bao chay_moc.py luu diem luu (chi khi json luu_moc: true)."""
            if LUU_MOC:
                self.moc_can = ten
                print(f"[MOC] yeu cau luu {ten}", flush=True)

        def vao_buoc_mang(self, t, BP, yaw, arm):
            """Ghi lai trang thai dau buoc (khoi cung: vi tri tuong doi 2 de, goc 2 than)."""
            self.t_mb = t
            self.m_P = [BP[0, :2].copy(), BP[1, :2].copy()]
            self.m_yaw = [float(yaw[0]), float(yaw[1])]
            self.m_D = BP[0, :2] - BP[1, :2]              # vector R1 -> R0, giu khong doi
            self.m_phi, self.m_y1 = 0.0, float(yaw[1])
            ten = self.ds[self.mb][0]
            mid = (BP[0, :2] + BP[1, :2]) / 2
            if LAT_KEP:
                if getattr(self, "y_gap", None) is None:   # nap moc cu (chua co y_gap): lay y hien tai
                    self.y_gap = float(mid[1]) - LAT_LAN_DY if ten == "DI_NGANG" else float(mid[1])
                    print(f"[MANG] CANH BAO: chua co y luc gap -> uoc tu y hien tai {self.y_gap:+.3f}", flush=True)
                lan_y, dich_y = self.y_gap + LAT_LAN_DY, self.y_gap + LAT_DICH_DY
            else:
                lan_y, dich_y = MANG_LAN_Y, MANG_Y
            if ten == "LUI":
                d = np.array([np.cos(yaw[0]) + np.cos(yaw[1]), np.sin(yaw[0]) + np.sin(yaw[1])])
                d = d / max(np.hypot(*d), 1e-6)
                self.m_dich = mid - MANG_LUI * d
            elif ten == "TRANH":
                hx_ = float(B5_DAU[0])
                if mid[0] < hx_ and mid[0] > hx_ - MANG_TRANH:
                    self.m_dich = np.array([hx_ - MANG_TRANH, mid[1]])
                    print(f"[MANG] TRANH: khoi o ({mid[0]:.2f},{mid[1]:.2f}) ben trai nguoi (dau x {hx_:+.2f}), cach {hx_ - mid[0]:.2f} m "
                          f"< {MANG_TRANH} -> di ra x {self.m_dich[0]:.2f} roi moi XOAY", flush=True)
                else:
                    self.m_dich = mid.copy()
                    print(f"[MANG] TRANH: khoi o ({mid[0]:.2f},{mid[1]:.2f}), dau x {hx_:+.2f} -> khong can tranh", flush=True)
            elif ten == "VE_LAN":
                self.m_dich = np.array([mid[0], lan_y])
            elif ten == "DI_NGANG":
                self.m_dich = np.array([PX, mid[1]])
            elif ten == "DI_TOI":
                self.m_dich = np.array([PX, dich_y])
            elif ten in ("LAT0", "LAT1"):
                r = int(ten[-1])
                o = 1 - r
                g = self.kep_the_gioi(BP, yaw, arm)
                self.l_r, self.l_G, self.l_Go = r, g[r].copy(), g[o].copy()
                c, sn = np.cos(yaw[r]), np.sin(yaw[r])
                v = BP[r, :2] - g[r]                      # kep -> de, trong he than robot (khong doi khi quay)
                self.l_vb = np.array([c * v[0] + sn * v[1], -sn * v[0] + c * v[1]])
                # chieu di vong: sau 90 do, de phai o phia XA kep robot kia (phia ngoai, khong quet qua ao)
                ccw = np.array([-v[1], v[0]])
                self.l_s = 1.0 if float(ccw @ (g[r] - g[o])) > 0 else -1.0
                dpsi = np.radians(LAT_YAW[r]) - float(yaw[r])
                self.l_tong = self.l_s * ((self.l_s * dpsi) % (2 * np.pi))   # tong goc phai quay (co dau)
                self.l_da, self.l_y = 0.0, float(yaw[r])
                self.l_print = -1.0
            elif ten == "MO_KHE":
                self.luu_moc("moc_xoay_xong")             # 2 robot da xoay/lat xong, dung yen (2 ben nguoi neu khe_sau DI_TOI)
                self.k_w0 = [w.copy() for w in self.w_mang]           # goc co tay goc (luc gap)
                plan = []
                n = int(round(KHE_MAX / KHE_NAC))
                for cach in KHE_CACH:
                    if cach == "dich":
                        dmax = max(float(np.max(np.abs(np.array(KHE_DICH[r], dtype=float) - self.k_w0[r]))) for r in (0, 1))
                        nd = max(1, int(np.ceil(np.degrees(dmax) / KHE_NAC - 1e-6)))
                        plan += [(cach, 100.0 * j / nd, True) for j in range(1, nd + 1)]       # % quang duong
                        continue
                    if cach.startswith("do_"):            # thu nhe 1 khop: +nac, ve 0, -nac, ve 0
                        plan += [(cach, KHE_NAC, True), (cach, 0.0, False), (cach, -KHE_NAC, True), (cach, 0.0, False)]
                        continue
                    s = -1.0 if cach.endswith("-") else 1.0
                    plan += [(cach, s * KHE_NAC * j, True) for j in range(1, n + 1)]       # len tung nac, co ghi
                    plan += [(cach, s * KHE_NAC * j, False) for j in range(n - 1, -1, -1)]  # ve 0 tung nac, khong ghi
                self.k_plan, self.k_i, self.k_tr, self.k_ket = plan, -1, None, []
                self.k_chon = None
                self.k_khop = "roll"                      # khop "vat" (vat kep quanh truc cua no); doi sau khi thu do_
                self.k_dz0 = [0.0, 0.0]
            elif ten == "XOAY":
                # chieu quay: diem giua duong di cua R0 (sau 90 do) phai nam NGUOC huong tay R1 (phia khong co ao / ban)
                d1 = np.array([np.cos(yaw[1]), np.sin(yaw[1])])
                D = self.m_D
                ccw = np.array([-D[1], D[0]])            # D quay +90 do
                self.m_s = -1.0 if float(ccw @ d1) > 0 else 1.0
            print(f"[MANG] buoc {self.mb + 1}/{len(self.ds)}: {ten} t={t:.1f}"
                  + (f" chieu={'nguoc kim dong ho' if self.m_s > 0 else 'thuan kim dong ho'}" if ten == "XOAY" else "")
                  + (f" dich=({self.m_dich[0]:.2f},{self.m_dich[1]:.2f})" if ten in ("LUI", "TRANH", "VE_LAN", "DI_NGANG", "DI_TOI") else "")
                  + (f" R{self.l_r} quay {np.degrees(self.l_tong):+.0f} do quanh kep ({self.l_G[0]:.2f},{self.l_G[1]:.2f})"
                     if ten in ("LAT0", "LAT1") else ""),
                  flush=True)
            self.events.append(f"MANG_{ten}")

        def khe_w(self, cach, deg):
            """Goc co tay 2 robot cho MO_KHE: pitch cung dau, roll doi xung."""
            w = [self.k_w0[0].copy(), self.k_w0[1].copy()]
            d = np.radians(deg)
            if cach == "dich":                            # deg = % quang duong toi goc tuyet doi KHE_DICH
                f = deg / 100.0
                return [w[r] + f * (np.array(KHE_DICH[r], dtype=float) - w[r]) for r in (0, 1)]
            khop = cach[3:] if cach.startswith("do_") else cach.rstrip("+-")
            if khop == "vat":
                khop = self.k_khop
            if khop in ("yaw", "roll") and cach not in ("roll",):   # doi xung: R0 +d, R1 -d (deg co dau)
                j = 0 if khop == "yaw" else 2
                w[0][j] += d
                w[1][j] -= d
                return w
            if cach in ("pitch", "ca2"):
                w[0][1] += KHE_PITCH_DAU * d
                w[1][1] += KHE_PITCH_DAU * d
            if cach in ("roll", "ca2"):
                w[0][2] += KHE_ROLL_DAU * d
                w[1][2] -= KHE_ROLL_DAU * d
            return w

        def buoc_mang(self, t, BP, yaw, JP, lift, arm, a):
            """1 buoc dieu khien MANG. Tra ve True khi xong ca giai doan."""
            ten, tmax = self.ds[self.mb]
            k = t - self.t_mb
            xong = False
            # tay: lift len MANG_LIFT, arm rut tu tu (MANG_ARM_V m/s) ve MANG_ARM; co tay giu goc luc gap
            for r in (0, 1):
                mt = max(MANG_ARM, self.arm_mang[r] - MANG_ARM_V * (t - self.t_mang0))
                lt = LAT_LIFT if (LAT_KEP and self.mb >= ([q[0] for q in self.ds].index("LAT0") if "LAT0" in [q[0] for q in self.ds] else 3)) else MANG_LIFT      # tu LAT0 tro di nang cao hon
                a[r, 3] = cmd(lt - lift[r], RATE["lift"], 3.0)
                a[r, 4] = float(np.clip(cmd(mt - arm[r], RATE["arm"], 3.0), -0.2, 0.2))
                self.arms[r].wrist(JP[r], self.w_mang[r], a)
            if ten == "NHAC":
                for r in (0, 1):                          # de dung yen tai cho
                    e = self.m_P[r] - BP[r, :2]
                    drive(a, r, 1.5 * e[0], 1.5 * e[1], yaw[r], 0.10)
                    a[r, 2] = float(np.clip(2.0 * wrap(self.m_yaw[r] - yaw[r]), -0.3, 0.3))
                xong = abs(MANG_LIFT - lift[0]) < LIFT_TOL and abs(MANG_LIFT - lift[1]) < LIFT_TOL and \
                    max(arm) < MANG_ARM + ARM_TOL
            elif ten in ("LUI", "TRANH", "VE_LAN", "DI_NGANG", "DI_TOI"):    # tinh tien ca khoi, khong xoay
                mid = (BP[0, :2] + BP[1, :2]) / 2
                e = self.m_dich - mid
                n = float(np.hypot(*e))
                v = e * min(1.2, MANG_V / max(n, 1e-6))
                for r, sg in ((0, 0.5), (1, -0.5)):
                    c = (mid + sg * self.m_D) - BP[r, :2]           # giu dung vi tri tuong doi
                    drive(a, r, v[0] + 1.5 * c[0], v[1] + 1.5 * c[1], yaw[r], MANG_V + 0.05)
                    a[r, 2] = float(np.clip(2.0 * wrap(self.m_yaw[r] - yaw[r]), -0.3, 0.3))
                xong = n < 0.03 and all(abs(wrap(self.m_yaw[r] - yaw[r])) < 0.05 for r in (0, 1))
            elif ten == "XOAY":                           # quay cung ca khoi quanh de R1
                self.m_phi += wrap(float(yaw[1]) - self.m_y1)
                self.m_y1 = float(yaw[1])
                phi = self.m_phi
                cp, sp = np.cos(phi), np.sin(phi)
                Dr = np.array([cp * self.m_D[0] - sp * self.m_D[1], sp * self.m_D[0] + cp * self.m_D[1]])
                tgt0 = BP[1, :2] + Dr
                e0 = tgt0 - BP[0, :2]
                ey0 = wrap(self.m_yaw[0] + phi - yaw[0])
                sai = max(float(np.hypot(*e0)), 0.5 * abs(ey0))
                con = np.pi - abs(phi)
                w = self.m_s * min(MANG_W, 0.8 * max(con, 0.0)) * float(np.clip((0.10 - sai) / 0.06, 0.0, 1.0))
                if con < 0.02:
                    w = 0.0
                # R1: xoay tai cho, giu de o cho cu
                e1 = self.m_P[1] - BP[1, :2]
                drive(a, 1, 1.5 * e1[0], 1.5 * e1[1], yaw[1], 0.10)
                a[1, 2] = float(np.clip(w, -0.4, 0.4))
                # R0: di vong (van toc tiep tuyen w x r) + sua sai vi tri, than quay cung goc
                ff = w * np.array([-Dr[1], Dr[0]])
                drive(a, 0, ff[0] + 1.5 * e0[0], ff[1] + 1.5 * e0[1], yaw[0], 0.25)
                a[0, 2] = float(np.clip(w + 2.0 * ey0, -0.5, 0.5))
                xong = con < 0.03 and float(np.hypot(*e0)) < 0.03 and abs(ey0) < 0.05
            elif ten in ("LAT0", "LAT1"):                 # robot l_r di vong quanh CHINH KEP cua no, robot kia dung giu
                r, o = self.l_r, 1 - self.l_r
                self.l_da += wrap(float(yaw[r]) - self.l_y)
                self.l_y = float(yaw[r])
                c, sn = np.cos(yaw[r]), np.sin(yaw[r])
                tgt = self.l_G + np.array([c * self.l_vb[0] - sn * self.l_vb[1], sn * self.l_vb[0] + c * self.l_vb[1]])
                e = tgt - BP[r, :2]
                g = self.kep_the_gioi(BP, yaw, arm)
                lech = float(np.hypot(*(g[r] - self.l_G)))
                con = abs(self.l_tong) - abs(self.l_da)
                sai = max(float(np.hypot(*e)), lech)
                w = self.l_s * min(LAT_W, 0.8 * max(con, 0.0)) * float(np.clip((0.08 - sai) / 0.05, 0.0, 1.0))
                if con < 0.02 or min(lift) < LAT_LIFT - 0.03:       # chua nang du cao thi chua quay
                    w = 0.0
                rr = tgt - self.l_G
                ff = w * np.array([-rr[1], rr[0]])        # van toc tiep tuyen cua de khi than quay w
                drive(a, r, ff[0] + 1.5 * e[0], ff[1] + 1.5 * e[1], yaw[r], 0.25)
                a[r, 2] = float(np.clip(w, -0.4, 0.4))
                e2 = self.m_P[o] - BP[o, :2]              # robot kia dung yen, giu goc
                drive(a, o, 1.5 * e2[0], 1.5 * e2[1], yaw[o], 0.10)
                a[o, 2] = float(np.clip(2.0 * wrap(self.m_yaw[o] - yaw[o]), -0.3, 0.3))
                if t - self.l_print >= 0.5 - 1e-6:
                    self.l_print = t
                    print(f"[LAT] R{r} t={t:.1f} da quay {np.degrees(self.l_da):+.0f}/{np.degrees(self.l_tong):+.0f} do | "
                          f"kep R{r} lech {100 * lech:.1f} cm ({g[r][0]:.2f},{g[r][1]:.2f}) | 2 kep cach nhau {np.hypot(*(g[0] - g[1])):.3f} m | "
                          f"yaw=({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f}) de{r}=({BP[r,0]:.2f},{BP[r,1]:.2f}) lift=({lift[0]:.2f},{lift[1]:.2f})",
                          flush=True)
                    if lech > LAT_CANH_BAO:
                        print(f"[LAT] CANH BAO: kep R{r} lech {100 * lech:.1f} cm > {100 * LAT_CANH_BAO:.0f} cm", flush=True)
                xong = con < 0.03 and float(np.hypot(*e)) < 0.03 and abs(LAT_LIFT - lift[0]) < LIFT_TOL and \
                    abs(LAT_LIFT - lift[1]) < LIFT_TOL
            elif ten == "MO_KHE":                         # de dung yen, nang lift, xoay co tay tung nac
                for r in (0, 1):
                    e = self.m_P[r] - BP[r, :2]
                    drive(a, r, 1.5 * e[0], 1.5 * e[1], yaw[r], 0.10)
                    a[r, 2] = float(np.clip(2.0 * wrap(self.m_yaw[r] - yaw[r]), -0.3, 0.3))
                    a[r, 3] = cmd(KHE_LIFT - lift[r], RATE["lift"], 3.0)
                xd = (int(self.arms[0].dk[0]), int(self.arms[1].dk[0]))
                g = self.kep_the_gioi(BP, yaw, arm)
                dkep = float(np.hypot(*(g[0] - g[1])))
                if self.k_i < 0:                          # 1) nang lift ca 2 cung luc, co tay giu goc goc
                    for r in (0, 1):
                        self.arms[r].wrist(JP[r], self.k_w0[r], a)
                    if all(abs(KHE_LIFT - lift[r]) < LIFT_TOL for r in (0, 1)):
                        print(f"[KHE] t={t:.1f} lift xong ({lift[0]:.2f},{lift[1]:.2f}) | xanh_dam ({xd[0]},{xd[1]}) | "
                              f"2 kep {dkep:.3f} m | co tay r0={np.round(JP[0, 8:11], 2)} r1={np.round(JP[1, 8:11], 2)}", flush=True)
                        self.k_i, self.k_tr, self.k_t0 = 0, None, t
                        self.k_dz0 = [getattr(self.arms[r], "ftdz", 0.0) for r in (0, 1)]
                        self.k_probe = {}
                        print(f"[KHE] goc 0: 2 dau ngon lech cao (trai-phai) R0 {100 * self.k_dz0[0]:+.1f} cm R1 {100 * self.k_dz0[1]:+.1f} cm", flush=True)
                        self.events.append("KHE_LIFT")
                else:
                    if self.k_i < len(self.k_plan):
                        cach, deg, ghi = self.k_plan[self.k_i]
                    else:                                 # 3) da thu het -> ve goc tot nhat
                        if self.k_chon is None and not KHE_CHON and "dich" in KHE_CACH:   # giu goc tuyet doi
                            self.k_chon = ("dich", 100.0, 0.0, 0.0, None, self.khe_w("dich", 100.0))
                            print(f"[KHE] xong -> GIU goc dich r0={np.round(self.k_chon[5][0], 2)} r1={np.round(self.k_chon[5][1], 2)}", flush=True)
                            self.k_tr, self.k_t0 = None, t
                        if self.k_chon is None and not KHE_CHON:   # khong chon: ve goc luc gap
                            self.k_chon = ("vat", 0.0, 0.0, 0.0, None, [w_.copy() for w_ in self.k_w0])
                            print(f"[KHE] thu xong -> ve goc luc gap, dung yen", flush=True)
                            self.k_tr, self.k_t0 = None, t
                        if self.k_chon is None:
                            self.k_chon = max(self.k_ket, key=lambda q: (min(q[2], q[3]), q[2] + q[3]))
                            q = self.k_chon
                            print(f"[KHE] CHON: {q[0]} {q[1]:.0f} do (xanh_dam R0 {q[2]:.0f}, R1 {q[3]:.0f}) "
                                  f"co tay r0={np.round(q[5][0], 2)} r1={np.round(q[5][1], 2)}", flush=True)
                            self.k_tr, self.k_t0 = None, t
                        cach, deg, ghi = self.k_chon[0], self.k_chon[1], False
                    w = self.khe_w(cach, deg)
                    err = max(float(self.arms[r].wrist(JP[r], w[r], a).max()) for r in (0, 1))
                    if self.k_tr is None and (err < 0.05 or t - self.k_t0 > 4.0):
                        self.k_tr, self.k_gh, self.k_sum = t, err >= 0.05, [0.0, 0.0, 0]
                    if self.k_tr is not None:
                        cho = KHE_CHO if (ghi or self.k_i >= len(self.k_plan)) else 0.3
                        if t - self.k_tr >= cho - 0.5:    # trung binh xanh_dam 0.5 s cuoi
                            self.k_sum = [self.k_sum[0] + xd[0], self.k_sum[1] + xd[1], self.k_sum[2] + 1]
                        if t - self.k_tr >= cho:
                            n_ = max(self.k_sum[2], 1)
                            m0, m1 = self.k_sum[0] / n_, self.k_sum[1] / n_
                            if self.k_i >= len(self.k_plan):
                                self.w_mang = [w[0].copy(), w[1].copy()]      # giu goc nay cho buoc sau / GIU
                                print(f"[KHE] t={t:.1f} GIU GOC TOT: {cach} {deg:.0f} do | xanh_dam ({m0:.0f},{m1:.0f}) | 2 kep {dkep:.3f} m | "
                                      f"co tay r0={np.round(JP[0, 8:11], 2)} r1={np.round(JP[1, 8:11], 2)}", flush=True)
                                self.events.append("KHE_TOT")
                                xong = True
                            else:
                                if ghi:
                                    self.k_ket.append((cach, deg, m0, m1, None, w))
                                    dz = [getattr(self.arms[r], "ftdz", 0.0) for r in (0, 1)]
                                    ten_k = cach
                                    if cach.startswith("do_"):        # thu khop: khop nao lam 2 ngon lech tren-duoi nhieu nhat = khop "vat"
                                        kh = cach[3:]
                                        self.k_probe[kh] = self.k_probe.get(kh, 0.0) + sum(abs(dz[r] - self.k_dz0[r]) for r in (0, 1))
                                        self.k_khop = max(self.k_probe, key=self.k_probe.get)
                                    elif cach.rstrip("+-") == "vat":
                                        ten_k = self.k_khop + cach[-1]
                                    print(f"[KHE] t={t:.1f} {ten_k:7s} {deg:+4.0f} do | co tay r0={np.round(JP[0, 8:11], 2)} "
                                          f"r1={np.round(JP[1, 8:11], 2)}{' (CHAM GIOI HAN?)' if self.k_gh else ''} | "
                                          f"ngon lech cao R0 {100 * dz[0]:+.1f} R1 {100 * dz[1]:+.1f} cm | "
                                          f"xanh_dam R0 {m0:.0f} R1 {m1:.0f} | 2 kep {dkep:.3f} m | lift ({lift[0]:.2f},{lift[1]:.2f})"
                                          + (f" | khop vat = {self.k_khop} {dict((k_, round(100 * v_, 1)) for k_, v_ in self.k_probe.items())}"
                                             if cach.startswith("do_") else ""), flush=True)
                                    self.events.append(f"KHE_{ten_k}_{deg:+.0f}".replace("+", "p").replace("-", "m"))
                                self.k_i, self.k_tr, self.k_t0 = self.k_i + 1, None, t
            if int(t * 20) % 20 == 0:
                g = self.kep_the_gioi(BP, yaw, arm)
                extra = f" phi={np.degrees(self.m_phi):.0f}" if ten == "XOAY" else ""
                print(f"[MANG] {ten}: 2 kep cach nhau {np.hypot(*(g[0] - g[1])):.3f} m (dau {self.kep_dau:.3f}) "
                      f"yaw=({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f}) de0=({BP[0,0]:.2f},{BP[0,1]:.2f}) "
                      f"de1=({BP[1,0]:.2f},{BP[1,1]:.2f}) lift=({lift[0]:.2f},{lift[1]:.2f}) arm=({arm[0]:.2f},{arm[1]:.2f}){extra}",
                      flush=True)
            if xong or k > tmax:
                if not xong:
                    print(f"[MANG] buoc {ten} HET GIO ({tmax} s) -> van di tiep", flush=True)
                self.mb += 1
                if self.mb >= len(self.ds):
                    g = self.kep_the_gioi(BP, yaw, arm)
                    self.kep_cuoi = float(np.hypot(*(g[0] - g[1])))
                    print(f"[MANG] XONG t={t:.1f}: 2 kep cach nhau {self.kep_cuoi:.3f} m (dau {self.kep_dau:.3f}, "
                          f"lech {100 * (self.kep_cuoi - self.kep_dau):+.1f} cm) yaw=({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f})",
                          flush=True)
                    self.events.append("MANG_XONG")
                    if "MO_KHE" not in [b[0] for b in self.ds]:
                        self.luu_moc("moc_xoay_xong")       # co MO_KHE: luu moc_mo_khe_xong sau khi do khe (GIU)
                    return True
                self.vao_buoc_mang(t, BP, yaw, arm)
            return False

        def cap_nhat_giai_doan(self, t):
            gd = self.tinh_giai_doan()
            if gd != self.giai_doan:
                self.giai_doan, self.t_gd = gd, t
                print(f"[GD] chuyen sang {gd} t={t:.1f}", flush=True)
                self.events.append(f"GD_{gd}")

        def snap(self, t, rgb, tags, info):
            if not SNAP:
                return
            if ANH_CHI and not any(tg.startswith(tuple(ANH_CHI)) for tg in tags):
                return
            try:
                if self.dir is None:
                    self.dir = os.path.join(SNAP_DIR, time.strftime("lan_%m%d_%H%M%S"))
                    os.makedirs(self.dir, exist_ok=True)
                    print(f"[ANH] luu anh vao {self.dir}", flush=True)
                ims = [np.array(rgb[i][..., :3], dtype=np.uint8) for i in range(5)]
                for r in (0, 1):
                    hi = ims[3 + r]
                    mark(hi, HEAD_T[r][0], HEAD_T[r][1], (0, 255, 0), 8)     # xanh la: cho ao can nam
                    if info[r][0] > 400:
                        mark(hi, info[r][1], info[r][2], (255, 0, 0), 6)    # do: tam ao dang thay
                    c = getattr(self, "corner", [None, None])[r]
                    if c is not None:
                        mark(hi, c[0], c[1], (255, 0, 255), 6)              # tim: goc gau ao dang thay
                        mark(hi, CORNER_U[r], c[1], (0, 255, 255), 6)       # xanh lo: cho kep cua minh se cham
                    box(ims[1 + r], *TIP_WIN, (0, 255, 0))                  # khung tim gau giua 2 ngon
                h = min(im.shape[0] for im in ims)
                sep = np.full((h, 4, 3), 255, np.uint8)
                row = []
                for i in range(5):
                    row += [ims[i][:h], sep]
                name = f"t{t:06.1f}_{'__'.join(tags)}.png"
                save_png(os.path.join(self.dir, name), np.concatenate(row[:-1], 1))
                print(f"[ANH] {name}", flush=True)
            except Exception as e:
                print(f"[ANH] loi luu anh: {e!r}", flush=True)

        def video(self, t, rgb, A0, A1):
            # luu 1 khung video: 5 camera canh nhau (overview, r0 wrist, r1 wrist, r0 head, r1 head) + thong tin trang thai
            try:
                if self.dir is None:
                    self.dir = os.path.join(SNAP_DIR, time.strftime("lan_%m%d_%H%M%S"))
                    os.makedirs(self.dir, exist_ok=True)
                    print(f"[ANH] luu anh vao {self.dir}", flush=True)
                vd = os.path.join(self.dir, "video")
                if self.vn == 0:
                    os.makedirs(vd, exist_ok=True)
                    with open(os.path.join(vd, "xem_video.html"), "w") as f:
                        f.write(VIDEO_HTML)
                ims = [np.array(rgb[i][..., :3], dtype=np.uint8) for i in range(5)]
                for r in (0, 1):
                    box(ims[1 + r], *TIP_WIN, (0, 255, 0))
                h = min(im.shape[0] for im in ims)
                sep = np.full((h, 4, 3), 255, np.uint8)
                row = []
                for i in range(5):
                    row += [ims[i][:h], sep]
                self.vn += 1
                save_png(os.path.join(vd, f"f_{self.vn:05d}.png"), np.concatenate(row[:-1], 1), 1)
                def inf(A):
                    return dict(s=A.s, xanh_dam=int(A.dk[0]), dz=(None if A.dz is None else round(float(A.dz[1]), 3)))
                self.vinfo.append(dict(t=round(t, 2), mode=self.mode, r0=inf(A0), r1=inf(A1)))
                import json as _j
                with open(os.path.join(vd, "info.js"), "w") as f:
                    f.write("var INFO=" + _j.dumps(self.vinfo) + ";\n")
            except Exception as e:
                print(f"[ANH] loi luu video: {e!r}", flush=True)

        def do_ban(self, obs, BP, r):
            """Do cao mat ban bang camera dau robot r (luc vua thay ao) -> TABLE_Z (thay hang so)."""
            global TABLE_Z
            try:
                z = do_cao_ban(np.asarray(obs["depth"])[CAM_DAU_IDX[r]], BP[r])
            except Exception as e:
                z = None
                print(f"[BAN] R{r} loi do: {e!r}", flush=True)
            if z is not None and 0.50 <= z <= 0.65:
                TABLE_Z = z
                print(f"[BAN] R{r} do mat ban bang camera dau: z = {z:.4f} m", flush=True)
            else:
                print(f"[BAN] R{r} do mat ban KHONG DAT ({z}) -> giu {TABLE_Z:.4f}", flush=True)

        def nhin_nguoi(self, obs, t, BP, yaw, a):
            """DAU episode (json nhin_nguoi): QUAY 2 de ve diem nguoi danh nghia (0, 0.45) -> DUNG 0.5 s -> uoc_luong_nguoi (camera dau)
            -> dat_nguoi -> VE goc cu -> XONG (SCAN bat dau tu dung tu the cu)."""
            ph = getattr(self, "nhin_pha", None)
            if ph is None:
                self.nhin_yaw0, self.nhin_pha, self.nhin_on, self.nhin_t = list(yaw), "QUAY", 0, t
                print(f"[NGUOI] t={t:.1f} bat dau nhin nguoi: yaw de ({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f})", flush=True)
                ph = "QUAY"
            if ph in ("QUAY", "VE"):
                e_ = []
                for r in (0, 1):
                    yt = (np.arctan2(0.45 - BP[r, 1], 0.0 - BP[r, 0]) if ph == "QUAY" else self.nhin_yaw0[r])
                    er = wrap(yt - yaw[r]); e_.append(abs(er))
                    a[r, 2] = float(np.clip(2.0 * er, -0.5, 0.5))
                self.nhin_on = self.nhin_on + 1 if max(e_) < 0.01 else 0
                if self.nhin_on >= (20 if ph == "QUAY" else 10) or t - self.nhin_t > 15.0:
                    if ph == "QUAY":
                        self.nhin_pha, self.nhin_t = "DUNG", t
                    else:
                        self.nhin_pha = "XONG"
                        print(f"[NGUOI] t={t:.1f} xong nhin nguoi, ve goc cu ({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f}) -> SCAN", flush=True)
            elif ph == "DUNG":
                a[:, 2] = 0.0
                if t - self.nhin_t >= 0.5:
                    k_ = None
                    try:
                        k_ = uoc_luong_nguoi(obs)
                    except Exception as e:
                        print(f"[NGUOI] loi uoc luong: {e!r}", flush=True)
                    self.nhin_lan = getattr(self, "nhin_lan", 0) + 1
                    if k_ is not None and (getattr(self, "nhin_tot", None) is None or k_[3] < self.nhin_tot[3]):
                        self.nhin_tot = k_                    # giu lan khop tot nhat qua cac lan thu
                    k_ = getattr(self, "nhin_tot", None)
                    if k_ is not None and k_[3] < NHIN_RES_MAX:
                        dat_ = True
                    elif self.nhin_lan < 4:                   # chua dat: cho them 0.5 s roi thu lai (toi da 4 lan)
                        print(f"[NGUOI] t={t:.1f} lan {self.nhin_lan} chua dat ({k_}) -> thu lai", flush=True)
                        self.nhin_t = t
                        return a
                    else:
                        dat_ = False      # 19/11: bo nguong 2x (seed 42 tu moc: chap nhan khop 2.2 cm -> lech 4.8 cm -> 5/50)
                    if dat_:
                        self.nguoi_uoc = (k_[0], k_[1], k_[2])
                        dat_nguoi(*self.nguoi_uoc)
                        print(f"[NGUOI] t={t:.1f} UOC LUONG: dau ({k_[0]:+.3f},{k_[1]:+.3f}) huong {k_[2]:+.1f} do | khop {100 * k_[3]:.1f} cm, {k_[4]} diem", flush=True)
                    else:
                        print(f"[NGUOI] t={t:.1f} UOC LUONG KHONG DAT ({k_}) -> giu vi tri seed 42", flush=True)
                    self.events.append("NGUOI_UOC")
                    self.nhin_pha, self.nhin_on, self.nhin_t = "VE", 0, t
            return a

        def __call__(self, obs):
            _t0 = time.perf_counter()
            try:
                obs = lam_sach_obs(obs)
                a = self.step(obs)
                hc_ = getattr(self, "hat_can", None) or getattr(self, "moc_can", None)   # 03/12 CHI GHI (phat trien): moi lan xin luu hat ao/moc -> luu 4 camera cung ten
                if GHI_CAM_CO_TAY and LUU_MOC and hc_ and hc_ != getattr(self, "_cam_ghi", None) and getattr(self, "dir", None):
                    self._cam_ghi = hc_
                    try:
                        np.savez_compressed(os.path.join(self.dir, f"cam_{hc_}.npz"), t=float(np.asarray(obs["simulation_time_s"]).ravel()[0]),
                                            rgb=np.asarray(obs["rgb"])[1:5, ..., :3].astype(np.uint8),
                                            depth=np.asarray(obs["depth"])[1:5].astype(np.float32) if "depth" in obs else np.zeros(0),
                                            base=np.asarray(obs["base_pose_world"], dtype=float).reshape(2, 7),
                                            jp=np.asarray(obs["joint_position"], dtype=float).reshape(2, 13))
                    except Exception as e_:
                        print(f"[GHI_CAM] loi {e_!r}", flush=True)
            except Exception as e:
                print("[DBG] loi:", repr(e), flush=True)
                a = np.zeros((2, 9))
            dt_ = time.perf_counter() - _t0
            self.el += dt_ + 0.05    # thoi gian tap tinh nhu evaluator (mo phong + thoi gian policy)
            try:
                self.do_tg(obs, dt_)
            except Exception:
                pass
            return np.clip(np.nan_to_num(a), -1, 1).astype(np.float32).reshape(2, 9)

        def do_tg(self, obs, dt_):
            tg_ = getattr(self, "tg", None)                # do thoi gian tinh moi buoc theo giai doan, in moi 10 s mo phong
            if tg_ is None:
                tg_ = self.tg = {"n": 0, "s": 0.0, "max": 0.0, "pha": {}, "t": None}
            ten_ = f"{getattr(self, 'mode', '?')}/{getattr(self, 'xt_pha', '-')}"
            tg_["n"] += 1; tg_["s"] += dt_; tg_["max"] = max(tg_["max"], dt_)
            tg_["pha"][ten_] = tg_["pha"].get(ten_, 0.0) + dt_
            try:
                ts_ = float(np.asarray(obs["simulation_time_s"]).ravel()[0])
            except Exception:
                ts_ = None
            if ts_ is not None:
                if tg_["t"] is None:
                    tg_["t"] = ts_
                elif ts_ - tg_["t"] >= 10.0:
                    nhat_ = max(tg_["pha"].items(), key=lambda kv: kv[1])
                    print(f"[TG] t={ts_:.1f} tinh tb {1000 * tg_['s'] / tg_['n']:.1f} ms/buoc, max {1000 * tg_['max']:.0f} ms ({tg_['n']} buoc)"
                          f" | nang nhat {nhat_[0]} {1000 * nhat_[1] / tg_['n']:.1f} ms/buoc | tong el {self.el:.1f} s", flush=True)
                    tg_.update(n=0, s=0.0, max=0.0, pha={}, t=ts_)

        def step(self, obs):
            _MASK_CACHE.clear()
            t = float(np.asarray(obs["simulation_time_s"]).ravel()[0])
            JP = np.asarray(obs["joint_position"], dtype=float).reshape(2, 13)
            BP = np.asarray(obs["base_pose_world"], dtype=float).reshape(2, 7)
            rgb = np.asarray(obs["rgb"])
            yaw = [yaw_of(BP[0, 3:7]), yaw_of(BP[1, 3:7])]
            if "fingertip_position_base" in obs:        # input BTC cho phep: vi tri 2 dau ngon trong he base
                FT = np.asarray(obs["fingertip_position_base"], dtype=float).reshape(2, 2, 3)
                for r in (0, 1):
                    self.arms[r].ftz = float(FT[r, :, 2].min())
                    self.arms[r].ftzc = float(FT[r, :, 2].mean())                 # do cao GIUA 2 dau ngon
                    self.arms[r].ftx = float(FT[r, :, 0].mean())
                    self.arms[r].fty = float(FT[r, :, 1].mean())
                    self.arms[r].ftdz = float(FT[r, 0, 2] - FT[r, 1, 2])     # ngon trai - ngon phai theo chieu cao (0 = 2 ngon nam ngang)
                    if self.arms[r].s in ("CLOSE", "CHECK"):   # 03/12: dem vai camera DAU quanh dau ngon (the gioi) -> CHECK khong phu thuoc cho kep
                        y_ = yaw_of(BP[r, 3:7]); f_ = FT[r].mean(0)
                        G_ = np.array([BP[r, 0] + np.cos(y_) * f_[0] - np.sin(y_) * f_[1], BP[r, 1] + np.sin(y_) * f_[0] + np.cos(y_) * f_[1], BP[r, 2] + f_[2]])
                        n_ = vai_quanh_kep(obs, G_, 0.04)
                        if self.arms[r].s == "CLOSE":
                            self.arms[r].vai_dau_close = n_
                        self.arms[r].vai_dau = n_
            a = np.zeros((2, 9))
            lift = [float(JP[0, 3]), float(JP[1, 3])]
            arm = [float(JP[0, 4:8].sum()), float(JP[1, 4:8].sum())]
            if getattr(self, "nguoi_uoc", None) is not None and NGUOI != tuple(self.nguoi_uoc):
                dat_nguoi(*self.nguoi_uoc)                # (nap moc) dat lai vi tri nguoi da uoc luong
            if NHIN_NGUOI and getattr(self, "nhin_pha", None) is None and t > 30.0:
                self.nhin_pha = "XONG"                     # chi nhin nguoi o DAU bai (2 robot o cho ban dau); nap moc giua chung: giu NGUOI dang co
                print(f"[NGUOI] t={t:.1f} qua muon de nhin nguoi -> giu vi tri dang co {NGUOI if NGUOI is not None else NGUOI_42}", flush=True)
            if NHIN_NGUOI and getattr(self, "nhin_pha", None) != "XONG":
                return self.nhin_nguoi(obs, t, BP, yaw, a)

            # camera: 0 tong quan, 1 co tay r0, 2 co tay r1, 3 dau r0, 4 dau r1
            hd = [blue_center(masks(rgb[3])[0]), blue_center(masks(rgb[4])[0])]
            # di toi sao cho GOC GAU AO (cho co khe gau) nam ngay truoc kep cua minh tren camera dau,
            # thay vi dua TAM AO ve diem demo (anh 14h29: 2 kep gap o giua gau, khong o 2 goc co khe)
            hg = list(hd)
            self.corner = [None, None]
            for r in (0, 1):
                if hd[r][0] > 400:
                    c = hem_corner(rgb[3 + r], hd[r][2], r)
                    if c is not None:
                        self.corner[r] = c
                        hg[r] = (hd[r][0], c[0] - CORNER_U[r] + HEAD_T[r][0], hd[r][2])
            cloth, hem = [], []
            r0w, r1w, c0w, c1w = TIP_WIN
            for k, i in enumerate((1, 2)):
                wb, wy = masks(rgb[i])
                cloth.append(int(wb.sum() + wy.sum()))
                hem.append(int(wy[r0w:r1w, c0w:c1w].sum()))
                im_ = rgb[i][..., :3].astype(np.int16)
                dm = (im_[..., 2] > im_[..., 0] + 40) & (im_[..., 2] > im_[..., 1] + 40) & (im_[..., 2] < 180) & (im_[..., 0] < 60)
                if dm.sum() > 50:
                    yd_, xd_ = np.nonzero(dm)
                    self.arms[k].dk = (int(dm.sum()), float(np.median(xd_)), float(np.median(yd_)))
                else:
                    self.arms[k].dk = (int(dm.sum()), -1.0, -1.0)
                self.arms[k].ug = int((wb | wy)[138:175, 60:196].sum())
                self.arms[k].dz = None
                try:                                    # depth (input BTC cho phep): do khoang cach THAT toi vai giua 2 dau ngon
                    if "depth" in obs:
                        dd = np.asarray(obs["depth"])[i][..., 0].astype(float)
                        ok = (np.asarray(obs["depth_valid"])[i][..., 0] if "depth_valid" in obs else dd > 0) & (dd > 0)
                        cm = (wb | wy) & ok
                        win = cm[120:180, 95:160]
                        dw = dd[120:180, 95:160][win]
                        if dw.size >= 30:
                            self.arms[k].dz = (int(dw.size), float(np.median(dw)), float(np.percentile(dd[cm], 5)))
                        # SLIDE: dn = do sau VAI GAN NHAT (mep gau), dt = do sau DAU NGON (diem gan nhat trong 2 o quanh 2 dau ngon, khong phai vai)
                        cmx = cm.copy(); cmx[:, :40] = False; cmx[:, 216:] = False; cmx[185:, :] = False
                        self.arms[k].dn = float(np.percentile(dd[cmx], 5)) if cmx.sum() >= 50 else None
                        pads = []
                        for (y0_, y1_, x0_, x1_) in ((115, 155, 30, 80), (115, 155, 176, 226)):
                            okk = ok[y0_:y1_, x0_:x1_] & ~cm[y0_:y1_, x0_:x1_]
                            if okk.sum() >= 20:
                                pads.append(float(np.percentile(dd[y0_:y1_, x0_:x1_][okk], 10)))
                        self.arms[k].dt = min(pads) if pads else None
                except Exception:
                    self.arms[k].dz = None

            if self.p0 is None:
                self.p0 = (float(BP[0, 0]), float(BP[0, 1]), float(np.cos(yaw[0])), float(np.sin(yaw[0])))
            x0, yy0, fx, fy = self.p0
            dx, dy = float(BP[0, 0]) - x0, float(BP[0, 1]) - yy0
            dl, df = -dx * fy + dy * fx, dx * fx + dy * fy
            if self.first:
                self.first = False
                ov = int(masks(rgb[0])[0].sum())
                self.d = 1 if ov >= 30 else -1
                print(f"[DBG] yaw spawn r0={yaw[0]:.2f} r1={yaw[1]:.2f} | quet {'trai' if self.d > 0 else 'phai'} truoc", flush=True)

            A0, A1 = self.arms
            for r in (0, 1):
                w, x, y, z = BP[r, 3:7]
                tilt = float(np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1))))
                self.arms[r].tilt = tilt
                if tilt > 8 and r not in self.nga_r:
                    # r000 11h10: robot_1 nghieng -> dung CA 2 robot -> robot_0 dang CHECK (da kep duoc) bi cat ngang.
                    # Gio: chi dung robot bi nghieng; dung het khi ca 2 cung nghieng.
                    self.nga_r.add(r)
                    self.events.append("B5_XO_NGHIENG")          # 27/11: chup anh luc robot nghieng (de xem nguyen nhan)
                    self.fallen = len(self.nga_r) == 2
                    print(f"[R{r}] NGHIENG {tilt:.0f} do -> dung robot nay (robot kia van chay)", flush=True)
                    self.events.append(f"R{r}_NGHIENG")
            if GRASP_ONLY and not self.kq_done and max(t, self.el) > KQ_TIME:
                # het gio ma chua in ket qua (ket o SCAN, bi nga, ...) -> van in de may toi uu cham diem
                mieng = 0
                for i in (3, 4):
                    im = rgb[i][..., :3].astype(np.int16)
                    rr, gg, bb = im[..., 0], im[..., 1], im[..., 2]
                    mieng += int(((bb > rr + 40) & (bb > gg + 40) & (bb < 150)).sum())
                print(f"[KQ] giu0={int(A0.s == 'HOLD')} giu1={int(A1.s == 'HOLD')} "
                      f"dau0={int(bool(A0.first_ok))} dau1={int(bool(A1.first_ok))} "
                      f"lan0={A0.tries} lan1={A1.tries} t={t:.1f} mieng={mieng}", flush=True)
                print(f"[KQ_LYDO] mode={self.mode} nga={sorted(self.nga_r)} r0={A0.s} r1={A1.s} "
                      f"thay_ao_dau r0={hd[0][0]} r1={hd[1][0]}", flush=True)
                self.kq_done = True
                self.snap(t, rgb, ["KET_QUA"], hd)
            if self.fallen:
                return np.zeros((2, 9))

            def follow_r0():
                ex1 = float(BP[0, 0]) + R1_OFFSET_X - float(BP[1, 0])
                ey1 = float(BP[0, 1]) - float(BP[1, 1])
                # e10 ban 1: R0 bi CACH_R1 ham, R1 chi nhich 1.5*sai so -> 2 robot bo 0.06 m/s. Them van toc R0 (ve +x) vao R1 de R1 chu dong tranh.
                ff = max(0.0, float(a[0, 0] * np.cos(yaw[0]) - a[0, 1] * np.sin(yaw[0])))
                drive(a, 1, 1.5 * ex1 + ff, 1.5 * ey1, yaw[1])
                a[1, 3] = cmd(LIFT_T - lift[1], RATE["lift"])
                return np.hypot(ex1, ey1)

            if self.mode == "SCAN":
                a[0, 3] = cmd(LIFT_T - lift[0], RATE["lift"])
                if hd[0][0] > SEE_N:
                    print(f"[R0] thay ao: n={hd[0][0]} cx={hd[0][1]:.0f}", flush=True)
                    self.do_ban(obs, BP, 0)
                    A0.go("NAV", t)
                    self.set_mode("GRASP", t)
                    self.luu_moc("moc_truoc_ban")
                else:
                    if df < FWD0:
                        a[0, 0] = 0.3
                    if self.d > 0 and dl > SCAN_L:
                        self.d = -1
                    elif self.d < 0 and dl < -SCAN_R:
                        self.d = 1
                    a[0, 1] = self.d * SCAN_V
                follow_r0()

            elif self.mode == "GRASP":
                if A0.s == "LOST":
                    A0.s = "IDLE"
                    self.set_mode("SCAN", t)
                else:
                    A0.step(t, JP[0], BP[0], *hg[0], cloth[0], hem[0],
                            A1.s in ("READY", "CLOSE", "WAIT"), A1.s == "HOLD", a)
                if A1.s in ("IDLE", "LOST"):
                    if follow_r0() < 0.15 and hd[1][0] > SEE_N:
                        print(f"[R1] thay ao: n={hd[1][0]} cx={hd[1][1]:.0f}", flush=True)
                        self.do_ban(obs, BP, 1)
                        A1.go("NAV", t)
                else:
                    A1.step(t, JP[1], BP[1], *hg[1], cloth[1], hem[1],
                            A0.s in ("READY", "CLOSE", "WAIT"), A0.s == "HOLD", a)
                both = A0.s == "HOLD" and A1.s == "HOLD" and t - A0.hold_t > HOLD_S and t - A1.hold_t > HOLD_S
                if GRASP_ONLY and not self.kq_done and (both or max(t, self.el) > KQ_TIME):
                    # do do mo mieng gau: so diem xanh DAM (mat trong ao) tren 2 camera dau
                    mieng = 0
                    for i in (3, 4):
                        im = rgb[i][..., :3].astype(np.int16)
                        rr, gg, bb = im[..., 0], im[..., 1], im[..., 2]
                        mieng += int(((bb > rr + 40) & (bb > gg + 40) & (bb < 150)).sum())
                    print(f"[KQ] giu0={int(A0.s == 'HOLD')} giu1={int(A1.s == 'HOLD')} "
                          f"dau0={int(bool(A0.first_ok))} dau1={int(bool(A1.first_ok))} "
                          f"lan0={A0.tries} lan1={A1.tries} t={t:.1f} mieng={mieng}", flush=True)
                    self.kq_done = True
                    self.snap(t, rgb, ["KET_QUA"], hd)
                if GRASP_ONLY:
                    pass
                elif both:
                    print("[PAIR] CA 2 ROBOT DA CAM GAU AO -> bat dau mac ao", flush=True)
                    A0.go("DRESS", t)
                    A1.go("DRESS", t)
                    self.ki, self.t_kf = 0, t
                    g = [BP[r, :2] + (arm[r] + C_GRIP) * np.array([np.cos(yaw[r]), np.sin(yaw[r])]) for r in (0, 1)]
                    self.S0 = float(np.clip(np.hypot(*(g[0] - g[1])), 0.25, 0.55))
                    print(f"[PAIR] 2 kep cach nhau {self.S0:.2f} m luc gap -> giu dung khoang nay khi mac ao", flush=True)
                    if MANG_MOI:
                        self.set_mode("MANG", t)
                        self.bat_dau_mang(t, BP, yaw, JP, arm)
                    else:
                        self.set_mode("DRESS", t)
                        print(f"[PAIR] buoc 1/{len(KF)}: {KF[0][0]}", flush=True)
                elif A0.s == "HOLD" and t - A0.hold_t > PAIR_WAIT:
                    print("[PAIR] robot_1 khong gap duoc -> robot_0 giu ao (chi diem gap)", flush=True)
                    self.set_mode("SOLO", t)

            elif self.mode == "SOLO":
                A0.step(t, JP[0], BP[0], *hd[0], cloth[0], hem[0], False, False, a)

            elif self.mode == "MANG":       # MANG moi: quay cung ca khoi quanh R1 (xem MANG_BUOC)
                if getattr(self, "vao_lai", False):        # vua nap moc: bat dau lai buoc hien tai (tham so json moi)
                    self.vao_lai = False
                    print(f"[MOC] vao lai buoc {self.ds[self.mb][0]} t={t:.1f}", flush=True)
                    self.vao_buoc_mang(t, BP, yaw, arm)
                if self.buoc_mang(t, BP, yaw, JP, lift, arm, a):
                    if DUNG_SAU_MANG:
                        print("[MANG] dung_sau_mang -> DUNG YEN GIU AO (chua lam CHUAN_BI / MAC)", flush=True)
                        self.set_mode("GIU", t)
                    else:
                        self.ki, self.t_kf = KF_I_CHUAN_BI, t      # bo qua KF MANG cu, vao CHUAN_BI
                        self.set_mode("DRESS", t)
                        print(f"[PAIR] buoc {self.ki + 1}/{len(KF)}: {KF[self.ki][0]}", flush=True)

            elif self.mode == "DRESS":
                kf = KF[self.ki]
                name, kind, tmax = kf[0], kf[1], kf[-1]
                S = self.S0
                if kind == "pair":
                    _, _, cx, cy, ang, l0, l1, m0, m1, _ = kf
                    th = np.radians(ang)
                    # robot_0 di vong qua phia +y, robot_1 qua phia -y; 2 de luon cach nhau S
                    tgt = [np.array([cx + S / 2 * np.cos(np.pi - th), cy + S / 2 * np.sin(np.pi - th)]),
                           np.array([cx + S / 2 * np.cos(-th), cy + S / 2 * np.sin(-th)])]
                    gx = [None, None]
                else:
                    _, _, by, bx, l0, l1, m0, m1, _ = kf
                    tgt = [np.array([PX + bx, by]), np.array([PX - bx, by])]
                    gx = [PX + S / 2, PX - S / 2]          # kep phai nam o day (sau khi da xoay ao)
                done = True
                for r, l, m in ((0, l0, m0), (1, l1, m1)):
                    e = tgt[r] - BP[r, :2]
                    dist = float(np.hypot(*e))
                    if self.stuck[r] is None or t - self.stuck[r][0] > 2.0:
                        if self.stuck[r] is not None and dist > 0.1 and \
                                np.hypot(*(BP[r, :2] - self.stuck[r][1])) < 0.02 and not self.blocked[r]:
                            print(f"[R{r}] bi chan o ({BP[r,0]:.2f},{BP[r,1]:.2f}), con cach {dist:.2f} m -> dung lai", flush=True)
                            self.blocked[r] = True
                        self.stuck[r] = (t, BP[r, :2].copy())
                    traveling = dist > 0.12 and not self.blocked[r]
                    if traveling:
                        if name.startswith("XOAY"):
                            vmax = 0.10
                        elif dist > 0.6 and kind == "pair":
                            vmax = 0.35
                        else:
                            vmax = 0.18
                        drive(a, r, 1.2 * e[0], 1.2 * e[1], yaw[r], vmax)
                        lt = min(l, 0.55) if kind == "side" else l
                        mt = min(m, 0.08)
                    else:
                        if not self.blocked[r]:
                            drive(a, r, 1.2 * e[0], 1.2 * e[1], yaw[r], 0.15)
                        lt, mt = l, m
                    # goc than: "pair" quay thang -y ; "side" xoay vao trong de kep o dung gx (theo do dai tay HIEN TAI)
                    if gx[r] is None:
                        yt = -np.pi / 2
                    else:
                        L = arm[r] + C_GRIP
                        c = float(np.clip((gx[r] - BP[r, 0]) / L, -0.6, 0.6))
                        yt = -float(np.arccos(c))
                    a[r, 2] = float(np.clip(2.0 * wrap(yt - yaw[r]), -0.5, 0.5))
                    a[r, 3] = cmd(lt - lift[r], RATE["lift"], 3.0)
                    a[r, 4] = float(np.clip(cmd(mt - arm[r], RATE["arm"], 3.0), -0.4, 0.4))
                    if traveling or abs(l - lift[r]) > LIFT_TOL or abs(m - arm[r]) > ARM_TOL or abs(wrap(yt - yaw[r])) > 0.08:
                        done = False
                    if float(JP[r, 11]) < KEP_LOST and int(t * 20) % 40 == 0:
                        print(f"[R{r}] ngon kep khep het ({float(JP[r, 11]):.3f}) - da tuot ao", flush=True)
                if int(t * 20) % 40 == 0:
                    g = [BP[r, :2] + (arm[r] + C_GRIP) * np.array([np.cos(yaw[r]), np.sin(yaw[r])]) for r in (0, 1)]
                    print(f"[PAIR] {name}: 2 kep cach nhau {np.hypot(*(g[0] - g[1])):.2f} m (luc gap {S:.2f}) "
                          f"yaw=({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f})", flush=True)
                wt = WRIST.get(name, W_GIU)
                for r in (0, 1):
                    # co tay doi goc tu tu (toi da 0.25 rad/s) de khong giat tuot ao
                    if self.wcur[r] is None:
                        self.wcur[r] = np.array(JP[r, 8:11], dtype=float)
                    step_w = np.clip(np.array(wt[r]) - self.wcur[r], -0.0125, 0.0125)
                    self.wcur[r] = self.wcur[r] + step_w
                    for j in range(3):
                        ew = float(self.wcur[r][j]) - float(JP[r, 8 + j])
                        if abs(wt[r][j] - self.wcur[r][j]) > WR_TOL:
                            done = False
                        a[r, 5 + j] = 0.0 if abs(ew) < 0.03 else float(np.clip(1.5 * ew, -0.5, 0.5))
                        if abs(ew) > WR_TOL:
                            done = False
                late = t - self.t_kf > tmax
                if done or late:
                    if late:
                        print(f"[PAIR] buoc {name} HET GIO (van di tiep)", flush=True)
                    self.events.append(f"xong_{self.ki + 1:02d}_{name}")
                    self.ki += 1
                    self.t_kf = t
                    self.stuck, self.blocked = [None, None], [False, False]
                    if DRESS_STEPS and self.ki >= DRESS_STEPS:
                        print(f"[PAIR] xong {DRESS_STEPS} buoc dau -> DUNG YEN GIU AO (dress_steps)", flush=True)
                        self.set_mode("GIU", t)
                    elif self.ki >= len(KF):
                        self.set_mode("RELEASE", t)
                    else:
                        print(f"[PAIR] buoc {self.ki + 1}/{len(KF)}: {KF[self.ki][0]}", flush=True)

            elif self.mode == "GIU":        # dress_steps: dung yen, KHONG mo kep, de xem ao co tuot khong
                wg = self.w_mang if getattr(self, "w_mang", None) is not None else W_GIU
                A0.wrist(JP[0], wg[0], a)
                A1.wrist(JP[1], wg[1], a)
                if getattr(self, "w_mang", None) is not None:   # MANG moi: GIU DE TAI CHO (ao cang keo 2 de xich lai - lan gd2_khe)
                    if getattr(self, "giu_P", None) is None:
                        self.giu_P = [BP[0, :2].copy(), BP[1, :2].copy()]
                        self.giu_yaw = [float(yaw[0]), float(yaw[1])]
                        g = self.kep_the_gioi(BP, yaw, arm)
                        d0 = float(np.hypot(*(g[0] - g[1])))
                        if KHE_KEP is not None and d0 > float(KHE_KEP):   # nhich 2 de lai gan DEU 2 BEN theo duong noi 2 kep
                            u = (g[0] - g[1]) / max(d0, 1e-6)
                            dd = 0.5 * (d0 - float(KHE_KEP))
                            self.giu_P[0] = self.giu_P[0] - dd * u
                            self.giu_P[1] = self.giu_P[1] + dd * u
                            print(f"[KHE_DO] t={t:.1f} 2 kep {d0:.3f} m -> {float(KHE_KEP):.3f} m: moi de nhich {100 * dd:.1f} cm vao trong", flush=True)
                        self.kd_t0, self.kd_ls = (t if "MO_KHE" in [b[0] for b in getattr(self, "ds", [])] else None), []
                    for r in (0, 1):
                        e = self.giu_P[r] - BP[r, :2]
                        drive(a, r, 1.5 * e[0], 1.5 * e[1], yaw[r], 0.10)
                        a[r, 2] = float(np.clip(2.0 * wrap(self.giu_yaw[r] - yaw[r]), -0.3, 0.3))
                if getattr(self, "kd_t0", None) is not None and int(t * 20) % 10 == 0:   # do khe moi 0.5 s
                    g = self.kep_the_gioi(BP, yaw, arm)
                    dk_ = float(np.hypot(*(g[0] - g[1])))
                    kh = [do_khe(rgb[3]), do_khe(rgb[4])]
                    xd_ = (int(self.arms[0].dk[0]), int(self.arms[1].dk[0]))
                    if t - self.kd_t0 >= KHE_DO_T - 2.0:
                        self.kd_ls.append((kh[0][0], kh[0][1], kh[0][3], kh[1][0], kh[1][1], kh[1][3], xd_[0], xd_[1], dk_))
                    if int(t * 20) % 20 == 0:
                        print(f"[KHE_DO] t={t:.1f} 2 kep {dk_:.3f} m | khe dau R0 max {kh[0][0]} tv {kh[0][1]:.0f} px ({kh[0][2]} cot, {kh[0][3]} px2) "
                              f"R1 max {kh[1][0]} tv {kh[1][1]:.0f} px ({kh[1][2]} cot, {kh[1][3]} px2) | xanh_dam co tay ({xd_[0]},{xd_[1]})", flush=True)
                    if t - self.kd_t0 >= KHE_DO_T:
                        m_ = np.mean(np.array(self.kd_ls, dtype=float), axis=0) if self.kd_ls else np.zeros(9)
                        print(f"[KHE_DO] KET QUA khe_kep={KHE_KEP} | 2 kep {m_[8]:.3f} m | khe dau R0 max {m_[0]:.0f} tv {m_[1]:.1f} px dt {m_[2]:.0f} | "
                              f"R1 max {m_[3]:.0f} tv {m_[4]:.1f} px dt {m_[5]:.0f} | xanh_dam co tay ({m_[6]:.0f},{m_[7]:.0f}) (trung binh {len(self.kd_ls)} lan do)", flush=True)
                        self.events.append("KHE_DO_XONG")
                        self.luu_moc("moc_mo_khe_xong")
                        self.kd_t0 = None
                if (XO_TAY and getattr(self, "w_mang", None) is not None and getattr(self, "giu_P", None) is not None
                        and getattr(self, "kd_t0", None) is None):
                    self.set_mode("XO_TAY", t)
                    self.xt_pha, self.xt_lift, self.xt_t0 = "NANG", None, t
                    self.xt_arm, self.xt_xoay_n, self.xt_ph_end = None, 0, None
                    print(f"[MAC] bat dau XO_TAY t={t:.1f}: tay {XT_TAY} cao {XT_CAO} ha {XT_HA} m @ {XT_V} m/s", flush=True)
                if getattr(self, "w_mang", None) is not None and int(t * 20) % 100 == 0:
                    g = self.kep_the_gioi(BP, yaw, arm)
                    print(f"[GIU] t={t:.1f} 2 kep cach nhau {np.hypot(*(g[0] - g[1])):.3f} m "
                          f"yaw=({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f})", flush=True)

            elif self.mode == "XO_TAY":     # dua 2 tay nguoi vao khe: NANG -> TIEN -> HA -> GIU_CUOI (co tay + khoang cach 2 kep giu nguyen)
                A0.wrist(JP[0], self.w_mang[0], a)
                A1.wrist(JP[1], self.w_mang[1], a)
                if XT_GIU_ARM:                            # giu arm (ao khong keo duoi arm -> 2 kep khong lech goc)
                    if getattr(self, "xt_arm", None) is None:
                        self.xt_arm = [float(arm[0]), float(arm[1])]
                        print(f"[MAC] t={t:.1f} GIU ARM ({arm[0]:.3f},{arm[1]:.3f}) suot XO_TAY", flush=True)
                    for r in (0, 1):                      # giu mem (gain 6, chan 0.3): gain 20 lam arm rung +-2 cm
                        a[r, 4] = float(np.clip(cmd(self.xt_arm[r] - arm[r], RATE["arm"], 6.0), -0.3, 0.3))
                for r in (0, 1):                          # de: bam giu_P (TIEN dich giu_P), KHONG quay
                    kd_ = (getattr(self, "khoa_de", None) or {}).get(r)
                    if kd_ is not None:                   # 28/11 KHOA DE (base_pose_world cua chinh robot - duoc phep): neo CUNG vi tri + huong, gain manh
                        self.giu_P[r] = np.array(kd_[0], dtype=float); self.giu_yaw[r] = float(kd_[1])
                        if KHOA_DE_MEM > 0:                   # 03/12 xo67: khoa de MEM -> dich = cho khoa + phan bu tinh o _toi (truoc day bi ghi de o day)
                            self.giu_P[r] = self.giu_P[r] + (getattr(self, "khoa_bu", None) or {}).get(r, np.zeros(2))
                        e = self.giu_P[r] - BP[r, :2]
                        drive(a, r, 2.5 * e[0], 2.5 * e[1], yaw[r], 0.15)
                        a[r, 2] = float(np.clip(4.0 * wrap(self.giu_yaw[r] - yaw[r]), -0.6, 0.6))
                        dy_ = abs(float(wrap(self.giu_yaw[r] - yaw[r])))
                        if (float(np.hypot(*e)) > 0.03 or dy_ > np.radians(5)) and int(t) != int(getattr(self, "khoa_in", {}).get(r, -1)):
                            self.khoa_in = {**getattr(self, "khoa_in", {}), r: int(t)}
                            print(f"[KHOA] t={t:.1f} R{r} de TROI {100 * float(np.hypot(*e)):.0f} cm, {np.degrees(dy_):.0f} do -> keo ve", flush=True)
                        continue
                    e = self.giu_P[r] - BP[r, :2]
                    drive(a, r, 1.5 * e[0], 1.5 * e[1], yaw[r], float(getattr(self, "xo_vde", None) or 0.10))
                    a[r, 2] = float(np.clip(2.0 * wrap(self.giu_yaw[r] - yaw[r]), -0.3, 0.3))
                g = self.kep_the_gioi(BP, yaw, arm)
                gm = 0.5 * (g[0] + g[1])
                zc = [getattr(self.arms[r], "ftzc", None) or lift[r] for r in (0, 1)]
                tay = np.array(XT_TAY, dtype=float)
                if self.xt_lift is None and XT_KEP is not None:     # dat lai khoang cach 2 kep: 2 de dich DEU 2 ben theo duong noi 2 kep
                    d0_ = float(np.hypot(*(g[0] - g[1])))
                    u_ = (g[0] - g[1]) / max(d0_, 1e-6)
                    for r in (0, 1):
                        self.giu_P[r] = self.giu_P[r] + (1 if r == 0 else -1) * 0.5 * (XT_KEP - d0_) * u_
                    print(f"[MAC] 2 kep {d0_:.3f} -> {XT_KEP:.3f} m", flush=True)
                if self.xt_lift is None:                  # lift dich de giua 2 dau ngon cao hon tay XT_CAO
                    self.xt_lift = [float(np.clip(lift[r] + tay[2] + XT_CAO - zc[r], 0.30, XT_LIFT_MAX)) for r in (0, 1)]
                    print(f"[MAC] NANG: kep z ({zc[0]:.3f},{zc[1]:.3f}) -> {tay[2] + XT_CAO:.3f} | lift dich ({self.xt_lift[0]:.3f},{self.xt_lift[1]:.3f})"
                          f"{' (CHAM LIFT_MAX)' if max(self.xt_lift) >= XT_LIFT_MAX - 1e-6 else ''}", flush=True)
                lt = list(self.xt_lift)
                k = t - self.xt_t0
                if self.xt_pha == "NANG":
                    eb_ = max(float(np.hypot(*(self.giu_P[r] - BP[r, :2]))) for r in (0, 1))
                    if XT_DUONG and (all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1)) and eb_ < 0.015 or k > 10.0):
                        self.xt_hang = (["LUI", "XOAY", "NGANG"] + (["XOAY_BU"] if XT_XOAY_TU_DONG else []) + (["R1_DAT"] if XT_R1_DAT else [])
                                        + ["TIEN"])
                        self.xt_pha = "KE"
                        print(f"[MAC] t={t:.1f} NANG xong: kep z ({zc[0]:.3f},{zc[1]:.3f}) | giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) "
                              f"2 kep {np.hypot(*(g[0] - g[1])):.3f} m -> {self.xt_hang}", flush=True)
                        self.events.append("MAC_NANG_XONG")
                    elif XT_DUONG:
                        pass
                    elif all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1)) or k > 8.0:
                        self.xt_P0 = [self.giu_P[0].copy(), self.giu_P[1].copy()]
                        self.xt_y0 = list(self.giu_yaw)
                        self.xt_c = gm.copy()                       # tam quay = giua 2 kep
                        self.xt_pha, self.xt_t0 = "XOAY", t
                        print(f"[MAC] t={t:.1f} NANG xong: kep z ({zc[0]:.3f},{zc[1]:.3f}) | giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) "
                              f"-> XOAY ca khoi {XT_XOAY:+.0f} do quanh giua 2 kep", flush=True)
                        self.events.append("MAC_NANG_XONG")
                elif self.xt_pha == "XOAY":                       # quay CUNG: de + goc than quay cung 1 goc quanh giua 2 kep
                    ph_end = self.xt_ph_end if getattr(self, "xt_ph_end", None) is not None else np.radians(XT_XOAY)
                    ph = float(np.sign(ph_end) * min(abs(ph_end), XT_W * k))
                    c_, s_ = np.cos(ph), np.sin(ph)
                    for r in (0, 1):
                        v_ = self.xt_P0[r] - self.xt_c
                        self.giu_P[r] = self.xt_c + np.array([c_ * v_[0] - s_ * v_[1], s_ * v_[0] + c_ * v_[1]])
                        self.giu_yaw[r] = wrap(self.xt_y0[r] + ph)
                    eb = max(float(np.hypot(*(self.giu_P[r] - BP[r, :2]))) for r in (0, 1))
                    ey = max(abs(wrap(self.giu_yaw[r] - yaw[r])) for r in (0, 1))
                    if XT_DUONG and ((abs(ph) >= abs(ph_end) and eb < 0.015 and ey < 0.03) or k > abs(ph_end) / XT_W + 8.0):
                        self.xt_pha = "KE"
                        gl_ = self.goc_lech_kep(g)
                        print(f"[MAC] t={t:.1f} XOAY xong: yaw ({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f}) giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) "
                              f"| duong 2 kep lech duong 2 ban tay {gl_:+.1f} do", flush=True)
                        if getattr(self, "xt_la_bu", False) and abs(gl_) > XT_XOAY_TOL and getattr(self, "xt_xoay_n", 0) < XT_XOAY_LAN:
                            self.xt_hang.insert(0, "XOAY_BU")
                            print(f"[MAC] t={t:.1f} con lech {gl_:+.1f} do > {XT_XOAY_TOL:.0f} -> XOAY BU", flush=True)
                    elif (abs(ph) >= abs(ph_end) and eb < 0.015 and ey < 0.03) or k > abs(ph_end) / XT_W + 8.0:
                        d = tay[:2] + np.array(XT_LECH, dtype=float) - gm
                        self.xt_P0, self.xt_d = [self.giu_P[0].copy(), self.giu_P[1].copy()], d
                        self.xt_pha, self.xt_t0 = "TIEN", t
                        print(f"[MAC] t={t:.1f} XOAY xong: yaw ({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f}) giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) "
                              f"(tam {self.xt_c[0]:.3f},{self.xt_c[1]:.3f}) -> TIEN ({d[0]:+.3f},{d[1]:+.3f}) m", flush=True)
                        self.events.append("MAC_XOAY_XONG")
                elif self.xt_pha == "R1_DAT":                     # de R1 toi dich, KEP R1 dung yen (goc than + arm tinh lai moi buoc)
                    A_ = self.arms[1]
                    B0_, Bs_, K_ = self.r1d_B0, self.r1d_Bs, self.r1d_K
                    dd_ = float(np.hypot(*(Bs_ - B0_)))
                    s1_ = min(1.0, k * XT_R1_V / max(dd_, 1e-6))
                    Bt_ = B0_ + s1_ * (Bs_ - B0_)
                    v_ = K_ - Bt_; D_ = float(np.hypot(*v_))
                    ftx_, fty_ = float(getattr(A_, "ftx", 0.47)), float(getattr(A_, "fty", -0.09))
                    fxr_ = float(np.sqrt(max(D_ * D_ - fty_ * fty_, 0.0)))
                    self.xt_arm[1] = float(np.clip(arm[1] + (fxr_ - ftx_), 0.005, 0.45))
                    yt_ = float(np.arctan2(v_[1], v_[0]) - np.arctan2(fty_, fxr_))
                    self.giu_P[1] = Bt_
                    self.giu_yaw[1] = wrap(yt_)
                    self.w_mang[1][0] = float(self.r1d_w0 - wrap(yt_ - self.r1d_y0))     # co tay yaw bu goc than -> kep giu huong
                    eb_ = float(np.hypot(*(Bt_ - BP[1, :2]))); ey_ = abs(wrap(yt_ - yaw[1]))
                    if int(t * 10) % 10 == 0:
                        print(f"[R1D] t={t:.1f} s {s1_:.2f} | de1 ({BP[1,0]:.3f},{BP[1,1]:.3f}) dich ({Bt_[0]:.3f},{Bt_[1]:.3f}) | yaw1 {np.degrees(yaw[1]):.0f} -> "
                              f"{np.degrees(yt_):.0f} | arm1 {arm[1]:.3f} -> {self.xt_arm[1]:.3f} | co tay yaw {self.w_mang[1][0]:+.2f} | kep1 lech {100 * np.hypot(*(g[1] - K_)):.1f} cm", flush=True)
                    if (s1_ >= 1.0 and eb_ < 0.015 and ey_ < 0.03) or k > dd_ / max(XT_R1_V, 1e-3) + 10.0:
                        C0_ = tay[:2]; ps0_ = np.radians(XT_YAW_NGUOI)
                        fw0_ = np.array([np.sin(ps0_), -np.cos(ps0_)]); le0_ = np.array([np.cos(ps0_), np.sin(ps0_)])
                        tv_ = (C0_ + XT_TRUOC * fw0_) - gm
                        Bf_ = BP[1, :2] + tv_                     # de R1 sau TIEN (du doan)
                        tp_ = [np.array(B2_NGUOI[n_], dtype=float) for n_ in ("vai P", "khuyu P", "co tay P", "ngon P")]
                        def _dseg(p_, a_, b_):
                            ab_ = b_ - a_; u_ = float(np.clip((p_ - a_) @ ab_ / max(ab_ @ ab_, 1e-9), 0, 1)); return float(np.hypot(*(p_ - a_ - u_ * ab_)))
                        cach_ = min(_dseg(Bf_, tp_[i_], tp_[i_ + 1]) for i_ in range(3))
                        gl_ = self.goc_lech_kep(g); ln_ = float((gm - C0_) @ le0_)
                        dat_ = abs(gl_) < 5.0 and abs(ln_) < 0.03 and cach_ >= XT_R1_CACH_MIN
                        print(f"[KIEM_TRUOC_TIEN] t={t:.1f} goc 2 kep/2 ban tay {gl_:+.1f} do (<5) | tam lech ngang {100 * ln_:+.1f} cm (<3) | "
                              f"de R1 sau TIEN cach tay phai {100 * cach_:.1f} cm (>={100 * XT_R1_CACH_MIN:.0f}) | kep1 lech {100 * np.hypot(*(g[1] - K_)):.1f} cm "
                              f"| 2 kep {np.hypot(*(g[0] - g[1])):.3f} m -> {'DAT' if dat_ else 'KHONG DAT - DUNG, KHONG TIEN'}", flush=True)
                        self.events.append("MAC_R1_DAT_XONG")
                        if not dat_:                              # 19/11 chong treo: truoc day DUNG_KIEM dung yen mai -> van tien
                            print(f"[TREO] t={t:.1f} KIEM_TRUOC_TIEN khong dat -> VAN TIEN (khong dung yen)", flush=True)
                            self.events.append("CHONG_TREO_KIEM")
                        self.xt_pha = "KE"
                elif self.xt_pha == "DUNG_KIEM":
                    pass
                elif self.xt_pha == "DI":                         # tinh tien CUNG ca khoi: giua 2 kep -> self.xt_dich
                    dn = float(np.hypot(*self.xt_d))
                    f_ = min(1.0, k * XT_V_DE / max(dn, 1e-6))
                    for r in (0, 1):
                        self.giu_P[r] = self.xt_P0[r] + f_ * self.xt_d
                    eb = max(float(np.hypot(*(self.giu_P[r] - BP[r, :2]))) for r in (0, 1))
                    if (f_ >= 1.0 and eb < 0.015) or k > dn / max(XT_V_DE, 1e-3) + 8.0:
                        print(f"[MAC] t={t:.1f} {self.xt_ten} xong: giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) dich ({self.xt_dich[0]:.3f},{self.xt_dich[1]:.3f}) "
                              f"lech de {100 * eb:.1f} cm{' (HET GIO - BI CHAN?)' if eb >= 0.015 else ''}", flush=True)
                        self.events.append(f"MAC_{self.xt_ten}_XONG")
                        self.xt_pha = "KE"
                if self.xt_pha == "KE":                           # lay buoc ke tiep trong hang (duong DEN NGUOI)
                    C_ = tay[:2]
                    ps_ = np.radians(XT_YAW_NGUOI)
                    fw_ = np.array([np.sin(ps_), -np.cos(ps_)])       # huong mat nguoi (the gioi)
                    ten_ = self.xt_hang.pop(0) if self.xt_hang else None
                    self.xt_t0, k = t, 0.0
                    if ten_ == "R1_DAT":
                        tv_ = (C_ + XT_TRUOC * fw_) - gm                          # doan TIEN con lai
                        Bf_ = nguoi_sang_the_gioi(*XT_R1_DE)                       # de R1 luc cham nguoi (demo7, theo dau nguoi)
                        K_ = np.asarray(g[1], dtype=float).copy()
                        Bs_ = Bf_ - tv_
                        A_ = self.arms[1]; fty_ = abs(float(getattr(A_, "fty", -0.09)))
                        Dmin_ = float(np.hypot(float(getattr(A_, "ftx", 0.47)) - max(arm[1] - 0.005, 0.0), fty_)) + 0.01
                        if float(np.hypot(*(Bs_ - K_))) < Dmin_:
                            Bs_ = K_ + (Bs_ - K_) / max(float(np.hypot(*(Bs_ - K_))), 1e-6) * Dmin_
                        self.r1d_B0, self.r1d_Bs, self.r1d_K = BP[1, :2].copy(), Bs_, K_
                        self.r1d_y0, self.r1d_w0 = float(yaw[1]), float(self.w_mang[1][0])
                        if getattr(self, "xt_arm", None) is None:
                            self.xt_arm = [float(arm[0]), float(arm[1])]
                        self.xt_pha = "R1_DAT"
                        print(f"[MAC] t={t:.1f} R1_DAT: de1 ({BP[1,0]:.3f},{BP[1,1]:.3f}) -> ({Bs_[0]:.3f},{Bs_[1]:.3f}) ({100 * np.hypot(*(Bs_ - BP[1, :2])):.0f} cm) "
                              f"| kep1 giu tai ({K_[0]:.3f},{K_[1]:.3f}) | de R1 luc cham nguoi (demo7) ({Bf_[0]:.3f},{Bf_[1]:.3f})", flush=True)
                    elif ten_ in ("XOAY", "XOAY_BU"):
                        self.xt_P0 = [self.giu_P[0].copy(), self.giu_P[1].copy()]
                        self.xt_y0 = list(self.giu_yaw)
                        self.xt_c = gm.copy()
                        self.xt_pha = "XOAY"
                        self.xt_la_bu = ten_ == "XOAY_BU"
                        if self.xt_la_bu:             # XOAY_BU (sau NGANG, truoc mat nguoi): goc do tu 2 kep that
                            self.xt_ph_end = np.radians(-self.goc_lech_kep(g))
                            self.xt_xoay_n = getattr(self, "xt_xoay_n", 0) + 1
                        else:
                            self.xt_ph_end = None
                        print(f"[MAC] t={t:.1f} XOAY ca khoi {np.degrees(self.xt_ph_end) if self.xt_ph_end is not None else XT_XOAY:+.1f} do "
                              f"quanh giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}){' (BU, tinh tu 2 kep, lan %d)' % self.xt_xoay_n if self.xt_la_bu else ' (theo huong nguoi)'}", flush=True)
                    elif ten_ in ("LUI", "NGANG", "TIEN"):
                        if ten_ == "LUI":
                            dich_ = gm + (XT_XA - float((gm - C_) @ fw_)) * fw_
                        elif ten_ == "NGANG":
                            dich_ = C_ + XT_XA * fw_
                        else:
                            dich_ = C_ + XT_TRUOC * fw_
                        self.xt_ten, self.xt_dich = ten_, dich_
                        self.xt_P0 = [self.giu_P[0].copy(), self.giu_P[1].copy()]
                        self.xt_d = dich_ - gm
                        self.xt_pha = "DI"
                        print(f"[MAC] t={t:.1f} {ten_}: giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) -> ({dich_[0]:.3f},{dich_[1]:.3f}) "
                              f"({np.hypot(*self.xt_d):.2f} m)", flush=True)
                    else:
                        self.xt_pha = "HA" if XT_HA > 0 else "GIU_CUOI"
                        print(f"[MAC] t={t:.1f} DEN NGUOI xong: giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) z ({zc[0]:.3f},{zc[1]:.3f}) "
                              f"2 kep {np.hypot(*(g[0] - g[1])):.3f} m | de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) "
                              f"yaw ({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f}) -> {self.xt_pha}", flush=True)
                        self.events.append("MAC_DEN_NGUOI")
                elif self.xt_pha == "TIEN":
                    dn = float(np.hypot(*self.xt_d))
                    f_ = min(1.0, k * XT_V_DE / max(dn, 1e-6))
                    for r in (0, 1):
                        self.giu_P[r] = self.xt_P0[r] + f_ * self.xt_d
                    eb = max(float(np.hypot(*(self.giu_P[r] - BP[r, :2]))) for r in (0, 1))
                    if (f_ >= 1.0 and eb < 0.015) or k > dn / max(XT_V_DE, 1e-3) + 8.0:
                        self.xt_pha, self.xt_t0 = "HA", t
                        print(f"[MAC] t={t:.1f} TIEN xong: giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) tay ({tay[0]:.3f},{tay[1]:.3f}) "
                              f"lech de {100 * eb:.1f} cm", flush=True)
                        self.events.append("MAC_TIEN_XONG")
                elif self.xt_pha == "HA":
                    h = min(XT_HA, XT_V * k)
                    lt = [self.xt_lift[r] - h for r in (0, 1)]
                    if h >= XT_HA and all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1)) or k > XT_HA / max(XT_V, 1e-3) + 6.0:
                        self.xt_pha, self.xt_t0 = "GIU_CUOI", t
                        self.xt_lift = lt
                        print(f"[MAC] t={t:.1f} HA xong: kep z ({zc[0]:.3f},{zc[1]:.3f}) tay z {tay[2]:.3f}", flush=True)
                elif self.xt_pha == "GIU_CUOI":
                    if k >= XT_GIU:
                        self.xt_pha = "XONG"
                        print(f"[MAC] t={t:.1f} XO_TAY XONG: giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) z ({zc[0]:.3f},{zc[1]:.3f}) "
                              f"2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                        dn_ = []
                        for im_ in (rgb[3], rgb[4]):              # diem DEN (soc ao / toc nguoi) tren camera dau
                            im_ = np.asarray(im_)[..., :3].astype(np.int16)
                            mx_, mn_ = im_.max(-1), im_.min(-1)
                            m_ = (mx_ < 75) & (mx_ - mn_ < 25)
                            cs_ = np.nonzero(m_)[1]
                            dn_.append((int(m_.sum()), int(np.median(cs_)) if len(cs_) else -1))
                        print(f"[MAC] camera dau thay nguoi (diem den, cot giua): R0 {dn_[0]} R1 {dn_[1]}", flush=True)
                        self.events.append("XO_TAY_XONG")
                        self.luu_moc(XT_MOC)
                if XO_VAO and (self.xt_pha == "XONG" or self.xt_pha.startswith("B2_")) and not getattr(self, "xo_vao_xong", False) and not getattr(self, "xo_vao_dang", False):   # (B2_: nap moc luu dung luc vua vao B2)   # 30/11: dua tay vao ao THEO NGUOI LAI (thay B2/B4/B6)
                    self.xo_vao_dang, self.xo_i, self.xo_bd = True, 0, None
                    self.b5_l0 = [float(lift[0]), float(lift[1])]; self.b5_arm = [float(arm[0]), float(arm[1])]
                    self.b5_P0 = [BP[0, :2].copy(), BP[1, :2].copy()]; self.giu_P = [BP[0, :2].copy(), BP[1, :2].copy()]
                    self.xt_pha, self.xt_t0, k = "B5_XO_BUOC", t, 0.0
                    print(f"[VAO] t={t:.1f} bat dau dua tay vao ao theo nguoi lai: {len(XO_VAO)} buoc (bo B2/B4/B6)", flush=True)
                if B2 and self.xt_pha == "XONG":                # bat dau buoc 2 (sau khi nap moc_den_nguoi)
                    self.b2_g0 = [g[0].copy(), g[1].copy()]
                    self.b2_s = 0.0
                    self.b2_lt = [float(x) for x in self.xt_lift]
                    self.b2_tp = t
                    self.xt_pha, self.xt_t0, k = "B2_NANG", t, 0.0
                    print(f"[B2] t={t:.1f} bat dau: nang {B2_NANG} rut {B2_RUT} m @ {B2_V} m/s, de lui {B2_DE} (dung neu < {B2_DMIN} m), "
                          f"nang2 {B2_NANG2}, ha {B2_HA} | arm ({arm[0]:.3f},{arm[1]:.3f}) lift ({lift[0]:.3f},{lift[1]:.3f}) "
                          f"2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                if B5 and ((getattr(self, "vao_lai", False) and self.xt_pha.startswith(("B4_", "B6_")))   # nap moc_b4_XX / moc_gan_vai -> buoc 5
                           or self.xt_pha == "B6_DUNG"):   # 19/11 chong treo: ca khi tay ra khoi khe van sang B5
                    # (KHONG sang B5 neu B6 dung vi tay nguoi da ra khoi khe: R1 tha lam ao tuot - lan seed 43 14/11 13:39)
                    self.vao_lai = False
                    self.b5_P0 = [BP[0, :2].copy(), BP[1, :2].copy()]
                    self.giu_P = [BP[0, :2].copy(), BP[1, :2].copy()]
                    self.b5_l0 = [float(lift[0]), float(lift[1])]
                    self.b5_moc, self.b5_s = 0, 0.0
                    self.b5_arm = [float(arm[0]), float(arm[1])]          # giu arm CHU DONG (lenh 0 thi ao keo arm duoi ra)
                    self.b5_tien = B5_TIEN
                    self.b5_u = None
                    self.xt_pha, self.xt_t0, k = "B5_THA", t, 0.0
                    print(f"[B5] t={t:.1f} bat dau: R1 tha + lui {B5_R1_LUI} m; R0 tien {B5_TIEN} m, lift -> {B5_LIFT} @ {B5_V} m/s; ha nhanh -> {B5_HA_Z} | "
                          f"lift ({lift[0]:.3f},{lift[1]:.3f}) de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f})", flush=True)
                if self.xt_pha.startswith("B5_"):
                    ps_ = np.radians(XT_YAW_NGUOI)
                    fw_ = np.array([np.sin(ps_), -np.cos(ps_)])
                    ng_ = np.array([np.cos(ps_), np.sin(ps_)])           # ngang nguoi, ve phia R0 (+)
                    for r in (0, 1):
                        a[r, 4] = giu_arm_lenh(self.b5_arm[r], arm[r]) if GIU_ARM else 0.0
                    lt = [self.b5_l0[0], self.b5_l0[1]]
                    if B5_DAY and B5_R1_THEM > 0 and self.xt_pha in ("B5_DI", "B5_CHO_CO"):      # cach (d): R1 day cung luc R0 di
                        if getattr(self, "b5_r1_a1", None) is None:
                            self.b5_r1_a1, self.b5_r1_P1, self.b5_r1_s = float(self.b5_arm[1]), BP[1, :2].copy(), 0.0
                            self.b5_r1_tp, self.b5_r1_dung = t, False
                            print(f"[B5] t={t:.1f} R1 DAY TIEP {B5_R1_THEM} m cung luc R0 di: arm1 {arm[1]:.3f} (toi {B5_R1_ARM_MAX}), de1 ({BP[1,0]:.2f},{BP[1,1]:.2f})", flush=True)
                        dtr_ = max(0.0, t - self.b5_r1_tp)
                        self.b5_r1_tp = t
                        cu_ = self.b5_r1_s
                        if self.xt_pha == "B5_DI":
                            self.b5_r1_s = min(B5_R1_THEM, max(self.b5_r1_s, self.b5_s))
                        else:
                            self.b5_r1_s = min(B5_R1_THEM, self.b5_r1_s + B5_V * dtr_)
                        tg_ = self.b5_r1_a1 + self.b5_r1_s
                        am_ = min(tg_, B5_R1_ARM_MAX)
                        dd_ = tg_ - am_
                        dmin1_ = min(float(np.hypot(*(BP[1, :2] - np.array(pp_, dtype=float)))) for pp_ in B2_NGUOI.values())
                        if dd_ > 0 and dmin1_ < B5_R1_DMIN and not self.b5_r1_dung:
                            self.b5_r1_dung = True
                            print(f"[B5] t={t:.1f} R1 DE DUNG: gan nguoi {dmin1_:.3f} m < {B5_R1_DMIN}", flush=True)
                        if not self.b5_r1_dung:
                            self.giu_P[1] = self.b5_r1_P1 + dd_ * np.array([np.cos(yaw[1]), np.sin(yaw[1])])
                        self.b5_arm[1] = am_
                        if self.b5_r1_s > cu_ and am_ < B5_R1_ARM_MAX:
                            a[1, 4] = float(np.clip(B5_V / 1.21 + cmd(am_ - arm[1], RATE["arm"], ARM_GAIN), -1.0, 1.0))
                        if int(t * 20) % 20 == 0:
                            print(f"[B5] t={t:.1f} R1 day {100 * self.b5_r1_s:.1f} cm: arm1 {arm[1]:.3f} (dich {am_:.3f}) de1 tien {100 * dd_:.1f} cm "
                                  f"({BP[1,0]:.2f},{BP[1,1]:.2f}) kep1 z {zc[1]:.3f} gan nguoi {dmin1_:.3f}", flush=True)
                    if self.xt_pha == "B5_THA":                        # R1 mo kep (xung 0.2 s), cho B5_CHO s
                        if k < 0.2:
                            a[1, 8] = -1.0
                        if k >= B5_CHO:
                            self.events.append("B5_R1_THA")
                            print(f"[B5] t={t:.1f} R1 da mo kep -> lui", flush=True)
                            self.xt_pha, self.xt_t0 = "B5_R1_LUI", t
                    elif self.xt_pha == "B5_R1_LUI":                   # R1 lui ra ngoai (-ng_), R0 dung yen
                        f_ = min(B5_R1_LUI, 0.10 * k)
                        self.giu_P[1] = self.b5_P0[1] - f_ * ng_
                        if (f_ >= B5_R1_LUI and np.hypot(*(self.giu_P[1] - BP[1, :2])) < 0.03) or k > B5_R1_LUI / 0.10 + 6.0:
                            print(f"[B5] t={t:.1f} R1 lui xong: de1 ({BP[1,0]:.2f},{BP[1,1]:.2f})", flush=True)
                            self.events.append("B5_R1_LUI_XONG")
                            self.b5_P0[0] = BP[0, :2].copy()
                            if B5_HUONG == "dau":
                                v_ = np.array(B2_NGUOI["co"], dtype=float) - np.asarray(g[0][:2], dtype=float)
                                self.b5_tien = float(np.hypot(*v_)) + B5_QUA
                                self.b5_u = v_ / max(float(np.hypot(*v_)), 1e-6)
                                print(f"[B5] t={t:.1f} R0 huong DAU nguoi: kep0 ({g[0][0]:.2f},{g[0][1]:.2f}) -> dau {B2_NGUOI['co']} "
                                      f"huong ({self.b5_u[0]:+.2f},{self.b5_u[1]:+.2f}) tien {self.b5_tien:.3f} m", flush=True)
                            self.b5_tp, self.b5_cho_t = t, 0.0
                            self.xt_pha, self.xt_t0 = "B5_DI", t
                            if B5_CO:                              # do lo co truoc khi di (runner)
                                self.co_do, self.co_dung, self.b5_co_ten = None, None, ""
                                self.b5_pos = BP[0, :2].copy()
                                if LUU_MOC:
                                    self.hat_can = "moc_b5_00"
                                self.xt_pha = "B5_DO"
                            if B5_DAY:                             # R1 di toi truoc mat nguoi roi day (R0 dung yen cho)
                                fy_ = np.radians(XT_YAW_NGUOI) - np.pi / 2           # huong mat nguoi (goc the gioi)
                                T_ = np.array(B5_DAU, dtype=float) + B5_R1_REL[0] * fw_ + B5_R1_REL[1] * ng_
                                self.b5_r1_T = T_
                                if B5_R1_VONG is not None:     # di vong ngoai dau goi/ghe theo khung nguoi
                                    V_ = np.array(B5_DAU, dtype=float) + B5_R1_REL[0] * fw_ + B5_R1_VONG * ng_
                                    self.b5_r1_wp = [V_, T_]
                                    print(f"[B5] t={t:.1f} R1 di VONG: qua ({V_[0]:.2f},{V_[1]:.2f}) (truoc {B5_R1_REL[0]:.2f} trai {B5_R1_VONG:.2f}) roi vao dich", flush=True)
                                else:
                                    self.b5_r1_wp = [np.array([BP[1, 0], T_[1]]), T_]
                                self.b5_r1_i, self.b5_r1_tw = 0, t
                                self.giu_yaw[1] = float(wrap(fy_ + np.radians(B5_R1_REL[2])))
                                self.b5_l0[1] = B5_R1_LIFT
                                self.w_mang[1] = np.array(B5_R1_W, dtype=float)
                                print(f"[B5] t={t:.1f} R1 DI toi truoc mat nguoi: dich ({T_[0]:.2f},{T_[1]:.2f}) yaw {np.degrees(self.giu_yaw[1]):.1f} | "
                                      f"lift {B5_R1_LIFT} co tay {B5_R1_W}", flush=True)
                                self.xt_pha = "B5_R1_DI"
                    elif self.xt_pha == "B5_R1_DI":                    # R1 di theo diem trung gian toi truoc mat nguoi
                        wp_ = self.b5_r1_wp[min(self.b5_r1_i, len(self.b5_r1_wp) - 1)]
                        self.giu_P[1] = wp_.copy()
                        if self.b5_r1_i < len(self.b5_r1_wp) - 1 and (np.hypot(*(wp_ - BP[1, :2])) < 0.05
                                                                       or t - getattr(self, "b5_r1_tw", t) > B5_R1_WP_T):
                            print(f"[B5] t={t:.1f} R1 qua diem {self.b5_r1_i + 1}: de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) "
                                  f"con {100 * np.hypot(*(wp_ - BP[1, :2])):.0f} cm", flush=True)
                            self.b5_r1_i += 1
                            self.b5_r1_tw = t
                        ey_ = abs(wrap(self.giu_yaw[1] - yaw[1]))
                        if (self.b5_r1_i == len(self.b5_r1_wp) - 1 and np.hypot(*(self.b5_r1_T - BP[1, :2])) < 0.03
                                and ey_ < np.radians(3) and abs(B5_R1_LIFT - lift[1]) < LIFT_TOL) or k > 60.0:
                            print(f"[B5] t={t:.1f} R1 toi truoc mat nguoi{' (HET GIO)' if k > 60.0 else ''} sau {k:.1f} s: de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) "
                                  f"yaw {np.degrees(yaw[1]):.1f} lift1 {lift[1]:.3f} arm1 {arm[1]:.3f} co tay {np.round(JP[1, 8:11], 2).tolist()} kep1 {float(JP[1, 11]):.3f}", flush=True)
                            self.events.append("B5_R1_TOI")
                            self.b5_r1_a0 = float(arm[1])
                            self.xt_pha, self.xt_t0 = "B5_R1_DUOI", t
                    elif self.xt_pha == "B5_R1_DUOI":                  # R1 duoi arm b5_r1_duoi m trong b5_r1_duoi_t s (kep mo, day ao)
                        f_ = min(1.0, k / max(B5_R1_DUOI_T, 1e-3))
                        tg_ = self.b5_r1_a0 + f_ * B5_R1_DUOI
                        ff_ = (B5_R1_DUOI / max(B5_R1_DUOI_T, 1e-3)) / 1.21 if f_ < 1.0 else 0.0
                        a[1, 4] = float(np.clip(ff_ + cmd(tg_ - arm[1], RATE["arm"], ARM_GAIN), -1.0, 1.0))
                        if (f_ >= 1.0 and abs(tg_ - arm[1]) < 0.02) or k > B5_R1_DUOI_T + 3.0:
                            self.b5_arm[1] = float(tg_)
                            print(f"[B5] t={t:.1f} R1 DUOI xong sau {k:.2f} s: arm1 {self.b5_r1_a0:.3f} -> {arm[1]:.3f} (dich {tg_:.3f}) | lift1 {lift[1]:.3f} "
                                  f"kep1 z {zc[1]:.3f}", flush=True)
                            self.xt_pha, self.xt_t0 = "B5_R1_GIU", t
                    elif self.xt_pha == "B5_R1_GIU":                   # R1 giu yen 1 s roi R0 bat dau
                        if k >= 1.0:
                            print(f"[B5] t={t:.1f} R1 DAY XONG: arm1 {arm[1]:.3f} lift1 {lift[1]:.3f} kep1 z {zc[1]:.3f} -> R0 bat dau", flush=True)
                            self.events.append("B5_R1_DAY_XONG")
                            if LUU_MOC:
                                self.luu_moc("moc_r1_day")
                            self.b5_P0[0] = BP[0, :2].copy()
                            self.b5_tp, self.b5_cho_t = t, 0.0
                            self.xt_pha, self.xt_t0 = "B5_DI", t
                    elif self.xt_pha.startswith(("B5_TL_", "B5_XO_")) or ((B5_TL or B5_XO) and self.xt_pha == "B5_DI" and not getattr(self, "tl_xong", False)):
                        # 23/11 theo teleop co ma sat: R1 day giua 2 tay o do cao ban tay (xem TL_R1/TL_R0)
                        M_ = np.array([(B2_NGUOI["ngon T"][0] + B2_NGUOI["ngon P"][0]) / 2, (B2_NGUOI["ngon T"][1] + B2_NGUOI["ngon P"][1]) / 2, XT_TAY[2]])
                        V_ = np.array([B2_NGUOI["vai T"][0], B2_NGUOI["vai T"][1], TL_VAI_Z])
                        def _kn(O, f, l, dz):                          # khung nguoi -> the gioi
                            return np.array([O[0] + f * fw_[0] + l * ng_[0], O[1] + f * fw_[1] + l * ng_[1], O[2] + dz])
                        def _toi(r, P):                                # dua diem kep robot r toi P (arm doc huong robot, de ngang, lift)
                            e_ = np.array([np.cos(yaw[r]), np.sin(yaw[r])]); p_ = np.array([-np.sin(yaw[r]), np.cos(yaw[r])])
                            gr_ = np.array([float(g[r][0]), float(g[r][1]), float(zc[r])])
                            d_ = P - gr_
                            am_ = arm[r] + float(d_[:2] @ e_)
                            amax_ = min(0.50, TL_ARM_MAX)
                            if getattr(self, "xo_sau_dang", False) and float(P[2]) < float(TL_VAI_Z) - 0.05:   # 26/11 CHONG NGHIENG: kep thap -> khong vuon xa (de tien thay tay)
                                amax_ = min(amax_, 0.25)
                            if getattr(self, "xo_arm_max", None) is not None:            # 27/11: buoc dat arm toi da -> de tu tien gan (tay co, nang khoe)
                                amax_ = min(amax_, float(self.xo_arm_max))
                            ac_ = float(np.clip(am_, 0.0, amax_))
                            self.b5_arm[r] = ac_
                            self.giu_P[r] = BP[r, :2] + float(d_[:2] @ p_) * p_ + (am_ - ac_) * e_
                            if (getattr(self, "khoa_de", None) or {}).get(r) is not None:   # 28/11 KHOA DE: de dung yen, chi arm + lift voi toi
                                self.giu_P[r] = np.array(self.khoa_de[r][0], dtype=float)
                                if KHOA_DE_MEM > 0:                       # 03/12 KHOA DE MEM: arm het tam (thieu/thua) + lech ngang -> doi de bu (<= KHOA_DE_MEM m)
                                    bu_ = (am_ - ac_) * e_ + float(d_[:2] @ p_) * p_
                                    if KHOA_DE_TUYET:                     # 03/12: tinh DE CAN DUNG truc tiep: de = dich - (lech kep hien tai + (arm moi - arm) e) -> khong dao dong
                                        ft_ = gr_[:2] - BP[r, :2] + (ac_ - arm[r]) * e_
                                        bu_ = (np.asarray(P[:2], float) - ft_) - np.asarray(self.khoa_de[r][0], float)
                                    if KHOA_NGANG_MAX >= 0:                 # 03/12: de giu NGANG (doi xung), chi doc tu do
                                        nh_ = np.asarray(ng_[:2], float) / max(float(np.linalg.norm(ng_[:2])), 1e-9)
                                        bn_ = float(np.clip(bu_ @ nh_, -KHOA_NGANG_MAX, KHOA_NGANG_MAX)); bd_ = bu_ - float(bu_ @ nh_) * nh_
                                        nd_ = float(np.hypot(*bd_))
                                        if nd_ > KHOA_DE_MEM:
                                            bd_ = bd_ * (KHOA_DE_MEM / nd_)
                                        bu_ = bd_ + bn_ * nh_
                                    nb_ = float(np.hypot(*bu_))
                                    if KHOA_NGANG_MAX < 0 and nb_ > KHOA_DE_MEM:
                                        bu_ = bu_ * (KHOA_DE_MEM / nb_)
                                    self.giu_P[r] = self.giu_P[r] + bu_
                                    self.khoa_bu = {**(getattr(self, "khoa_bu", None) or {}), r: np.asarray(bu_, float)}   # 03/12 xo67: doan lai de KHONG ghi de phan bu
                                if r in getattr(self, "ngam_cho", ()):         # 28/11 xo45: CHI ngam khi dang DI TOI KEP (gap); dang giu ao -> xoay than keo lech ao (R0 xoay 30 do)
                                    # 28/11 xo52: ngam bi DAO DONG roi troi (yaw 79 -> -66 do) -> (1) chi ngam khi than da ve gan huong khoa (< 5 do),
                                    # (2) gioi han TONG goc ngam +-20 do quanh huong khoa goc, (3) giam toc do ngam 1/2.
                                    y0_ = getattr(self, "khoa_y0", {}).get(r, self.khoa_de[r][1])
                                    if abs(float(wrap(self.khoa_de[r][1] - yaw[r]))) < np.radians(5):
                                        lat_ = float(d_[:2] @ p_)               # xo44: tay chia lech 10 do -> hut 16 cm: XOAY THAN tai cho de ngam (nguoi lai lam vay)
                                        R_ = max(float(np.hypot(*(gr_[:2] - BP[r, :2]))), 0.3)
                                        dyw_ = float(np.clip(0.4 * lat_ / R_, -0.01, 0.01))
                                        ym_ = float(y0_ + np.clip(wrap(self.khoa_de[r][1] + dyw_ - y0_), -np.radians(20), np.radians(20)))
                                        self.khoa_de[r] = (self.khoa_de[r][0], float(wrap(ym_)))
                            dmin_ = getattr(self, "xo_de1_min", None)
                            dmin_ = TL_DE_MIN if dmin_ is None else dmin_
                            if r == 1 and dmin_ > 0:                # de R1 khong lan vao nguoi (buoc XO co the doi "de1_min")
                                fde_ = float((self.giu_P[1] - M_[:2]) @ fw_)
                                if fde_ < dmin_:
                                    self.giu_P[1] = self.giu_P[1] + (dmin_ - fde_) * fw_
                            self.b5_l0[r] = float(np.clip(lift[r] + d_[2], 0.02, float(getattr(self, "xo_lift_max", None) or 1.10)))
                            return float(np.linalg.norm(d_))
                        def _noi(ds, tau):                             # noi suy moc thoi gian
                            if tau <= ds[0][0]:
                                return np.array(ds[0][1:], dtype=float)
                            for (t0_, *a0_), (t1_, *a1_) in zip(ds[:-1], ds[1:]):
                                if tau <= t1_:
                                    w_ = (tau - t0_) / max(t1_ - t0_, 1e-6)
                                    return (1 - w_) * np.array(a0_, dtype=float) + w_ * np.array(a1_, dtype=float)
                            return np.array(ds[-1][1:], dtype=float)
                        if self.xt_pha == "B5_DI":
                            self.tl_P1 = BP[1, :2].copy()
                            hu_ = TL_HUONG1[0] * fw_ + TL_HUONG1[1] * ng_
                            self.tl_yaw1 = float(np.arctan2(hu_[1], hu_[0]))
                            D_ = _kn(M_, TL_DE1[0], TL_DE1[1], 0.0)[:2]
                            l1_ = float((BP[1, :2] - M_[:2]) @ ng_)
                            self.tl_wp = [_kn(M_, TL_DE1[0], l1_, 0.0)[:2], D_]
                            self.tl_i = 0
                            self.giu_P[0] = BP[0, :2].copy()
                            print(f"[TL] t={t:.1f} BAT DAU (theo teleop co ma sat): giua 2 dau ngon ({M_[0]:.3f},{M_[1]:.3f},{M_[2]:.3f}) vai T ({V_[0]:.3f},{V_[1]:.3f}) "
                                  f"| R1 de ({BP[1,0]:.2f},{BP[1,1]:.2f}) -> ({D_[0]:.2f},{D_[1]:.2f}) huong {np.degrees(self.tl_yaw1):.0f} do | R0 kep ({g[0][0]:.3f},{g[0][1]:.3f},{zc[0]:.3f})", flush=True)
                            self.events.append("B5_TL_BAT_DAU")
                            self.xt_pha, self.xt_t0, k = "B5_TL_RUT", t, 0.0
                        if self.xt_pha == "B5_TL_RUT":                 # R1 rut arm + ha lift (giu de), R0 dung yen
                            self.b5_arm[1] = 0.05
                            self.b5_l0[1] = TL_LIFT_DI
                            self.giu_P[1] = self.tl_P1
                            if (arm[1] < 0.07 and abs(lift[1] - TL_LIFT_DI) < 0.03) or k > 8.0:
                                print(f"[TL] t={t:.1f} R1 rut xong: arm1 {arm[1]:.3f} lift1 {lift[1]:.3f}", flush=True)
                                self.xt_pha, self.xt_t0 = "B5_TL_DI", t
                        elif self.xt_pha == "B5_TL_DI":                # R1 de toi giua truoc mat (2 diem), roi xoay
                            wp_ = self.tl_wp[min(self.tl_i, len(self.tl_wp) - 1)]
                            self.giu_P[1] = wp_.copy()
                            self.b5_arm[1] = 0.05
                            self.b5_l0[1] = TL_LIFT_DI
                            con_ = float(np.hypot(*(wp_ - BP[1, :2])))
                            if self.tl_i < len(self.tl_wp) and (con_ < 0.03 or t - self.xt_t0 > 15.0):
                                print(f"[TL] t={t:.1f} R1 toi diem {self.tl_i + 1}: de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) con {100 * con_:.0f} cm", flush=True)
                                self.tl_i += 1
                                self.xt_t0 = t
                            if self.tl_i >= len(self.tl_wp):
                                self.giu_yaw[1] = self.tl_yaw1
                                if abs(wrap(self.tl_yaw1 - yaw[1])) < np.radians(3) or t - self.xt_t0 > 10.0:
                                    print(f"[TL] t={t:.1f} R1 VAO CHO: de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) yaw {np.degrees(yaw[1]):.0f} (dich {np.degrees(self.tl_yaw1):.0f}) "
                                          f"kep1 ({g[1][0]:.3f},{g[1][1]:.3f},{zc[1]:.3f})", flush=True)
                                    self.events.append("B5_TL_VAO_CHO")
                                    if LUU_MOC:
                                        self.luu_moc("moc_tl_vao_cho")      # 23/11: thu cach day nhanh hon (bo doan R1 di vong)
                                    self.tl_R0_0 = np.array([float(g[0][0]), float(g[0][1]), float(zc[0])])
                                    self.xt_pha, self.xt_t0, k = ("B5_XO_BUOC" if B5_XO else "B5_TL_DAY"), t, 0.0
                                    self.xo_i, self.xo_bd = 0, None
                        elif self.xt_pha == "B5_XO_BUOC":              # 24/11 xo ong tay theo quy tac (XO_BUOC)
                            DS_ = XO_VAO if getattr(self, "xo_vao_dang", False) else (XO_SAU if getattr(self, "xo_sau_dang", False) else XO_BUOC)
                            if getattr(self, "xo_vao_dang", False) and self.xo_i >= len(DS_):   # 30/11: xong dua tay vao ao -> sang B5 (R1 tha, di vong, TL, xo)
                                print(f"[VAO] t={t:.1f} XONG {len(DS_)} buoc dua tay vao ao -> B5", flush=True)
                                self.events.append("VAO_XONG")
                                self.xo_vao_dang, self.xo_vao_xong = False, True
                                self.xo_i, self.xo_bd, self.khoa_buoc = 0, None, None
                                self.xo_nhay_dem, self.xo_thu_dem = {}, {}
                                self.xt_pha, self.xt_t0 = ("B5_DUNG" if XO_VAO_KET == "dung" else "B6_DUNG"), t   # 01/12: "dung" = ca bai lam trong xo_vao (theo lai4)
                                continue_xo_ = True
                            elif self.xo_i >= len(DS_):
                                print(f"[XO] t={t:.1f} XONG {len(DS_)} buoc -> {'dung (het xo_sau)' if getattr(self, 'xo_sau_dang', False) else XO_KET}", flush=True)
                                self.events.append("B5_XO_XONG")
                                self.tl_xong = True
                                self.b5_arm[1] = 0.05
                                self.giu_P = [BP[0, :2].copy(), BP[1, :2].copy()]
                                self.b5_l0 = [float(lift[0]), float(lift[1])]
                                self.b5_P0[0] = BP[0, :2].copy()
                                if XO_KET == "sau" and XO_SAU and not getattr(self, "xo_sau_dang", False):   # 26/11: KHONG qua dau 1 phia (QD) - vao thang doan ket doi xung
                                    self.xo_sau_dang, self.xo_i, self.xo_bd, self.xo_khoa0 = True, 0, None, None
                                    self.tl_xong = False
                                    print(f"[XO] t={t:.1f} xo tay xong -> vao thang XO_SAU ({len(XO_SAU)} buoc), khong QD", flush=True)
                                    if LUU_MOC:
                                        self.luu_moc(str(getattr(self, "xo_ten_moc_sau", None) or "moc_truoc_qua_dau"))
                                    self.xt_pha, self.xt_t0 = "B5_XO_BUOC", t
                                elif XO_KET == "dung" or getattr(self, "xo_sau_dang", False):
                                    self.xt_pha, self.xt_t0 = "B5_DUNG", t
                                else:
                                    self.xt_pha, self.xt_t0 = "B5_DI", t      # "qd": R0 qua dinh dau (B5_QD)
                            else:
                                B_ = DS_[self.xo_i]
                                self.ngam_cho = tuple(B_.get("ngam", ()))          # 28/11: robot nao duoc xoay than ngam (buoc gap tu them robot dang gap)
                                if B_.get("gap") is not None:
                                    self.ngam_cho = self.ngam_cho + (int(B_["gap"].get("r", 1)),)
                                kk_ = (getattr(self, "xo_sau_dang", False), self.xo_i)
                                if getattr(self, "khoa_buoc", None) != kk_:       # 28/11 KHOA DE: ap dung 1 lan khi vao buoc
                                    self.khoa_buoc = kk_
                                    if not hasattr(self, "khoa_de") or self.khoa_de is None:
                                        self.khoa_de = {}
                                    DX_ = B_.get("khoa_de_dx")              # 03/12: 2 DE DOI XUNG qua duong giua 2 tay (camera)
                                    if DX_ is not None:
                                        Ta_ = diem_song_tay("T", (0.0, 0.0, 0.0)); Pa_ = diem_song_tay("P", (0.0, 0.0, 0.0))
                                        md_ = (Ta_[:2] + Pa_[:2]) / 2; ac_ = (Ta_[:2] - Pa_[:2]) / np.linalg.norm(Ta_[:2] - Pa_[:2])
                                        fa_ = np.asarray(B2_NGUOI["khuyu T"][:2], float) + np.asarray(B2_NGUOI["khuyu P"][:2], float) - Ta_[:2] - Pa_[:2]
                                        fa_ = fa_ - (fa_ @ ac_) * ac_; fa_ = fa_ / np.linalg.norm(fa_)        # huong doc tay (dau ngon -> khuyu)
                                        n0_, d0_ = float((BP[0, :2] - md_) @ ac_), float((BP[0, :2] - md_) @ fa_)
                                        n1_, d1_ = float((BP[1, :2] - md_) @ ac_), float((BP[1, :2] - md_) @ fa_)
                                        if isinstance(DX_, dict):                # ngang = nua be ngang nguoi (mep ngoai tay, camera) + "them"; doc GIU cua tung robot
                                            hw_ = max(abs(float((Ta_[:2] - md_) @ ac_)), abs(float((Pa_[:2] - md_) @ ac_))) + float(DX_.get("nua_tay", 0.04))
                                            ngang_ = hw_ + float(DX_.get("them", 0.27)); doc_ = None
                                            print(f"[KHOA] t={t:.1f} nua be ngang nguoi (camera) {100 * hw_:.1f} cm -> de ngang +-{100 * ngang_:.1f} cm", flush=True)
                                        else:
                                            ngang_ = (abs(n0_) + abs(n1_)) / 2 if DX_ == "tb" else float(DX_[0])
                                            doc_ = (d0_ + d1_) / 2 if DX_ == "tb" else float(DX_[1])
                                        af_ = float(np.arctan2(fa_[1], fa_[0]))
                                        th_ = (float(wrap(yaw[0] - af_)) - float(wrap(yaw[1] - af_))) / 2 * (1.0 if n0_ > 0 else -1.0)
                                        for r_, sg_ in ((0, 1.0 if n0_ > 0 else -1.0), (1, -1.0 if n0_ > 0 else 1.0)):
                                            dr_ = (d0_ if r_ == 0 else d1_) if doc_ is None else doc_
                                            P_ = md_ + sg_ * ngang_ * ac_ + dr_ * fa_
                                            y_ = float(wrap(af_ + sg_ * th_))
                                            self.khoa_de[r_] = (np.array(P_, float), y_)
                                            self.khoa_y0 = {**getattr(self, "khoa_y0", {}), r_: y_}
                                            print(f"[KHOA] t={t:.1f} R{r_} DE DOI XUNG: ngang {100 * sg_ * ngang_:+.1f} doc {100 * dr_:+.1f} cm yaw {np.degrees(y_):.0f}"
                                                  f" (dang ngang {100 * (n0_ if r_ == 0 else n1_):+.1f} doc {100 * (d0_ if r_ == 0 else d1_):+.1f} yaw {np.degrees(yaw[r_]):.0f})", flush=True)
                                    for r_ in (0, 1):
                                        q_ = B_.get(f"khoa_de{r_}")
                                        if q_ is None:
                                            continue
                                        if q_ is False:
                                            self.khoa_de.pop(r_, None); print(f"[KHOA] t={t:.1f} R{r_} MO khoa de", flush=True); continue
                                        if q_ == "dang":
                                            P_, y_ = BP[r_, :2].copy(), float(yaw[r_])
                                        else:
                                            O_ = M_ if r_ == 1 else V_
                                            P_ = O_[:2] + float(q_[0]) * np.asarray(fw_[:2], float) + float(q_[1]) * np.asarray(ng_[:2], float)
                                            ay_ = np.radians(float(q_[2])); hy_ = np.cos(ay_) * np.asarray(fw_[:2], float) + np.sin(ay_) * np.asarray(ng_[:2], float)
                                            y_ = float(np.arctan2(hy_[1], hy_[0]))
                                        self.khoa_de[r_] = (np.array(P_, float), y_)
                                        self.khoa_y0 = {**getattr(self, "khoa_y0", {}), r_: y_}       # huong khoa GOC (gioi han ngam +-20 do)
                                        print(f"[KHOA] t={t:.1f} R{r_} KHOA de tai ({P_[0]:.2f},{P_[1]:.2f}) yaw {np.degrees(y_):.0f} (dang ({BP[r_,0]:.2f},{BP[r_,1]:.2f}) yaw {np.degrees(yaw[r_]):.0f})", flush=True)
                                g0_ = np.array([float(g[0][0]), float(g[0][1]), float(zc[0])])
                                g1_ = np.array([float(g[1][0]), float(g[1][1]), float(zc[1])])
                                if getattr(self, "xo_khoa0", None) is not None:      # CHONG TUOT: tay trai da vao -> R0 khoa chat
                                    self.giu_P[0] = self.xo_khoa0[0].copy(); self.b5_arm[0] = self.xo_khoa0[1]; self.b5_l0[0] = self.xo_khoa0[2]
                                if B_.get("vong") is not None:                       # 24/11 VONG PHAN HOI CAMERA: day 1.5 cm -> nhin -> qua chua
                                    tay_ = B_["vong"]; ri_ = 0 if tay_ == "left" else 1
                                    kt_ = "T" if tay_ == "left" else "P"
                                    tip_ = np.array([B2_NGUOI["ngon " + kt_][0], B2_NGUOI["ngon " + kt_][1], XT_TAY[2]])
                                    elb_ = np.array(B6_TAY[ri_][0], dtype=float)
                                    u_ = (elb_ - tip_) / np.linalg.norm(elb_ - tip_)
                                    co_ = np.array(B2_NGUOI["co tay " + kt_], dtype=float)
                                    s_co_ = float((co_ - tip_[:2]) @ u_[:2]) / max(float(np.hypot(*u_[:2])) ** 2, 1e-6) * 1.0
                                    V_ = getattr(self, "xo_v", None)
                                    if V_ is None or V_.get("i") != self.xo_i:
                                        V_ = self.xo_v = dict(i=self.xo_i, P0=g1_.copy(), s=0.0, pha="day", tp=t, tb=t, n=0, lac=0, gp=g1_.copy(), w0=None)
                                        print(f"[VONG] t={t:.1f} BAT DAU tay {tay_}: day doc cang tay tu kep1 ({g1_[0]:.3f},{g1_[1]:.3f},{g1_[2]:.3f}), "
                                              f"huong ({u_[0]:+.2f},{u_[1]:+.2f},{u_[2]:+.2f}), co tay o {100 * s_co_:.0f} cm tu dau ngon", flush=True)
                                    if B_.get("khoa_r0", True) and getattr(self, "xo_khoa0", None) is None and tay_ == "right" and getattr(self, "xo_vao", {}).get("left"):
                                        pass
                                    dich_ = V_["P0"] + V_["s"] * u_
                                    if V_["pha"] == "day":
                                        con_ = _toi(1, dich_)
                                        if con_ < 0.015 or t - V_["tp"] > 2.0:
                                            V_["pha"], V_["tp"] = "cho", t
                                    elif V_["pha"] == "cho":
                                        _toi(1, dich_)
                                        if t - V_["tp"] > 0.5:
                                            V_["pha"] = "nhin"
                                    if V_["pha"] == "nhin":
                                        kq_ = nhin_cua_tay(obs, tip_, elb_, s_co_)
                                        V_["n"] += 1
                                        sd_ = '?' if kq_['s_da'] is None else '%+.0f' % (100 * kq_['s_da'])
                                        print(f"[VONG] t={t:.1f} tay {tay_} lan nhin {V_['n']}: da day {100 * V_['s']:.1f} cm | DA ban tay {kq_['n_da']} diem (doc tay {sd_} cm, "
                                              f"co tay {100 * s_co_:.0f}), VAI quanh co tay {kq_['n_xanh']}, da sat mep vai {kq_['n_ke']} -> "
                                              f"{'BAN TAY DA RA' if kq_['qua'] else 'chua'}", flush=True)
                                        if self.dir is None and LUU_MOC:
                                            self.dir = os.path.join(SNAP_DIR, time.strftime("lan_%m%d_%H%M%S")); os.makedirs(self.dir, exist_ok=True)
                                        if self.dir is not None:
                                            ve_nhin_cua(obs, kq_, os.path.join(self.dir, f"t{t:06.1f}_VONG_{tay_}_{V_['n']:02d}_{'QUA' if kq_['qua'] else 'chua'}.png"))
                                        if kq_["qua"]:
                                            self.xo_vao = dict(getattr(self, "xo_vao", {}), **{tay_: True})
                                            print(f"[VONG] t={t:.1f} TAY {tay_.upper()} DA VAO ONG TAY (camera) sau {V_['n']} lan nhin", flush=True)
                                            self.events.append(f"B5_XO_VAO_{tay_.upper()}")
                                            if tay_ == "left" and B_.get("khoa_r0", True):
                                                self.xo_khoa0 = (BP[0, :2].copy(), float(arm[0]), float(lift[0]))
                                                print(f"[VONG] t={t:.1f} KHOA R0 (giu ong tay trai) tai de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) arm {arm[0]:.3f} lift {lift[0]:.3f}", flush=True)
                                            self.xo_v = None; self.xo_i += 1; self.xo_bd = None
                                        else:
                                            dg_ = float(np.linalg.norm(g1_ - V_["gp"]))
                                            V_["gp"] = g1_.copy()
                                            if V_["s"] > 0 and dg_ < 0.005 and V_["lac"] < 4:      # KET -> lac co tay +-10 do
                                                V_["lac"] += 1
                                                if V_["w0"] is None:
                                                    V_["w0"] = np.array(self.w_mang[1], dtype=float)
                                                w_ = V_["w0"].copy(); w_[0] += np.radians(10.0) * (1 if V_["lac"] % 2 else -1)
                                                self.w_mang[1] = w_
                                                print(f"[VONG] t={t:.1f} tay {tay_} KET (kep di {100 * dg_:.1f} cm) -> lac co tay {'+' if V_['lac'] % 2 else '-'}10 do", flush=True)
                                            else:
                                                V_["s"] = min(float(B_.get("max", 0.08)), V_["s"] + float(B_.get("buoc", 0.015)))
                                            V_["pha"], V_["tp"] = "day", t
                                            if V_["n"] >= int(B_.get("nhin_max", 10)) or t - V_["tb"] > float(B_.get("tmax", 25.0)):
                                                print(f"[VONG] t={t:.1f} tay {tay_} HET LUOT ({V_['n']} lan nhin, {t - V_['tb']:.0f} s) -> sang buoc sau", flush=True)
                                                if V_["w0"] is not None:
                                                    self.w_mang[1] = V_["w0"]
                                                self.xo_v = None; self.xo_i += 1; self.xo_bd = None
                                    lt = [self.b5_l0[0], self.b5_l0[1]]
                                    continue_xo_ = True
                                elif B_.get("nhay") is not None:                     # 26/11 RE NHANH THEO CAMERA: mat lo (ao chua trum dau) / mat kin
                                    J_ = B_["nhay"]
                                    Hd_ = _kn(V_, -0.02, -0.12, 0.11)                # tam dau so vai trai (tu the nguoi co dinh)
                                    if J_.get("kieu") == "da_co_tay":                # 27/11: DAU CON LO = nhieu DA (mat/co) trong 2 camera CO TAY (trong ao 3-418; lo 1000-1500)
                                        nda_ = 0
                                        for i_ in (1, 2):
                                            c_ = np.asarray(obs["rgb"][i_])[..., :3].astype(np.int16); r_, g_, b_ = c_[..., 0], c_[..., 1], c_[..., 2]
                                            nda_ += int(((r_ > 150) & (r_ > b_ + 25) & (g_ > b_) & ~((r_ > 170) & (g_ > 170) & (b_ < 110))).sum())
                                        lo_ = nda_ >= int(J_.get("da_min", 600))
                                        # 29/11 KET HOP NHIEU CAMERA: camera co tay R1 co the bi chinh mieng vai R1 dang kep che -> dem thieu.
                                        # Them camera DAU R1 (co dinh tren de, nhin truoc mat, depth -> chi dem da trong 13 cm quanh tam dau).
                                        # LO neu BAT KY camera nao thay ro mat (1 camera bi che khong lam sai). In tung camera de do nguong.
                                        try:
                                            nd_dau_ = int(da_quanh_dau(obs, Hd_, cams=(4,)))
                                        except Exception:
                                            nd_dau_ = -1
                                        if J_.get("dau_min") is not None and nd_dau_ >= int(J_["dau_min"]):
                                            lo_ = True
                                        print(f"[DO_DA] t={t:.1f} buoc {self.xo_i + 1}: co tay tong {nda_} | camera dau R1 quanh dau {nd_dau_}"
                                              f" -> {'LO' if lo_ else 'KIN'}", flush=True)
                                    elif J_.get("kieu") == "xanh_co_tay":            # 26/11: DAU DA VAO AO CHUA = vai xanh 2 camera CO TAY khi kep o sau gay
                                        mx_ = [masks(obs["rgb"][i_])[0] for i_ in (1, 2)]   # (trong ao: 17704-19637; dau lo: 6961-8401)
                                        nda_ = int(sum(int(m_.sum()) for m_ in mx_))
                                        lo_ = nda_ < int(J_.get("xanh_min", 12000))
                                    elif J_.get("kieu") == "tay_ra":                 # 28/11: BAN TAY da ra khoi cua ong tay chua (camera dau, nhin_cua_tay) - chua -> keo lai
                                        kt2_ = "T" if J_.get("tay", "right") == "left" else "P"; ri2_ = 0 if kt2_ == "T" else 1
                                        tip2_ = np.array([B2_NGUOI["ngon " + kt2_][0], B2_NGUOI["ngon " + kt2_][1], XT_TAY[2]])
                                        elb2_ = np.array(B6_TAY[ri2_][0], dtype=float); u2_ = (elb2_ - tip2_) / np.linalg.norm(elb2_ - tip2_)
                                        co2_ = np.array(B2_NGUOI["co tay " + kt2_], dtype=float)
                                        s2_ = float((co2_ - tip2_[:2]) @ u2_[:2]) / max(float(np.hypot(*u2_[:2])) ** 2, 1e-6)
                                        try:
                                            kq2_ = nhin_cua_tay(obs, tip2_, elb2_, s2_)
                                        except Exception as e2_:
                                            kq2_ = {"qua": False, "n_da": -1}; print(f"[NHAY] loi nhin_cua_tay: {e2_!r}", flush=True)
                                        nda_ = int(kq2_.get("n_da", 0)); lo_ = not bool(kq2_.get("qua"))
                                        print(f"[NHAY] t={t:.1f} tay {kt2_}: camera dau {kq2_.get('n_da')} diem da ban tay, {kq2_.get('n_xanh')} vai, ke {kq2_.get('n_ke')} -> {'CHUA RA' if lo_ else 'DA RA'}", flush=True)
                                    elif J_.get("kieu") == "kep_khung":              # 28/11: NGAM robot r da toi dung cho SO VOI NGUOI chua (khung vai T hoac giua 2 dau ngon)
                                        rk_ = int(J_.get("r", 0)); Ok_ = V_ if J_.get("goc", "vai") == "vai" else M_
                                        gk_ = (g0_ if rk_ == 0 else g1_) - Ok_
                                        fk_ = float(gk_[:2] @ np.asarray(fw_[:2], float)); lk_ = float(gk_[:2] @ np.asarray(ng_[:2], float)); zk_ = float(gk_[2])
                                        dk_ = {"f": fk_, "l": lk_, "dz": zk_}; ok_ = True
                                        for kk__, vv__ in J_.get("dk", {}).items():          # vd {"f_max": -0.12, "dz_min": 0.0}
                                            tr_, loai_ = kk__.rsplit("_", 1)
                                            ok_ = ok_ and ((dk_[tr_] <= float(vv__)) if loai_ == "max" else (dk_[tr_] >= float(vv__)))
                                        nda_ = int(round(100 * fk_)); lo_ = not ok_
                                        print(f"[NHAY] t={t:.1f} R{rk_} ngam so {'vai T' if J_.get('goc', 'vai') == 'vai' else 'giua 2 dau ngon'}: f {fk_:+.2f} l {lk_:+.2f} dz {zk_:+.2f} "
                                              f"(can {J_.get('dk', {})}) -> {'DAT' if ok_ else 'CHUA'}", flush=True)
                                    elif J_.get("kieu") == "cao_kep1":               # 27/11: NGAM R1 DA CAO HON DAU CHUA (cm tren do cao 2 dau ngon; dinh dau ~ -1 cm). Thap -> "lo" (lam lai)
                                        nda_ = int(round(100.0 * (float(g1_[2]) - float(M_[2]))))
                                        lo_ = nda_ < int(J_.get("cao_min_cm", 8))
                                    else:
                                        nda_ = da_quanh_dau(obs, Hd_)
                                        lo_ = nda_ >= int(J_.get("da_min", 200))
                                    dem_ = getattr(self, "xo_nhay_dem", {})
                                    kj_ = (getattr(self, "xo_sau_dang", False), self.xo_i)
                                    dem_[kj_] = dem_.get(kj_, 0) + 1; self.xo_nhay_dem = dem_
                                    nhan_ = J_.get("neu_lo") if lo_ else J_.get("neu_kin")
                                    if dem_[kj_] > int(J_.get("max", 2)):
                                        nhan_ = J_.get("het")
                                    DSn_ = [b_.get("nhan") for b_ in DS_]
                                    di_ = DSn_.index(nhan_) if nhan_ in DSn_ else self.xo_i + 1
                                    if J_.get("kieu") in ("kep_khung", "tay_ra"):
                                        print(f"[NHAY] t={t:.1f} buoc {self.xo_i + 1}: vi tri ngam -> {'CHUA' if lo_ else 'DAT'} -> sang buoc {di_ + 1} ({nhan_}) [lan {dem_[kj_]}]", flush=True)
                                    elif J_.get("kieu") == "cao_kep1":
                                        print(f"[NHAY] t={t:.1f} buoc {self.xo_i + 1}: ngam R1 cao {nda_:+d} cm so 2 dau ngon (can >= {J_.get('cao_min_cm', 8)}) -> {'THAP, lam lai' if lo_ else 'DU CAO'} -> sang buoc {di_ + 1} ({nhan_}) [lan {dem_[kj_]}]", flush=True)
                                    else:
                                     print(f"[NHAY] t={t:.1f} buoc {self.xo_i + 1}: {'camera CO TAY thay ' + str(nda_) + (' diem vai xanh' if J_.get('kieu') == 'xanh_co_tay' else ' diem DA') if J_.get('kieu') in ('xanh_co_tay', 'da_co_tay') else 'camera dau thay ' + str(nda_) + ' diem da quanh dau'} -> mat {'LO (ao chua trum dau)' if lo_ else 'KIN (ao trum dau)'}"
                                          f" -> sang buoc {di_ + 1} ({nhan_}) [lan {dem_[kj_]}]", flush=True)
                                    self.events.append("B5_XO_NHAY")
                                    self.xo_i, self.xo_bd, self.xo_g = di_, None, None
                                    lt = [self.b5_l0[0], self.b5_l0[1]]
                                    continue_xo_ = True
                                elif B_.get("vuot") is not None:                     # 28/11 VUOT ONG TAY LEN SAU (thay: "check do sau tay ao... vuot vuot"; 2 ban lai: lo co chi ve dau khi ong tay sau ~45 cm)
                                    # 1 robot (mac dinh R1, R0 van giu ao), 1 tay: DO mep ong tay bang camera DAU (do_sau_tay) -> du sau thi xong;
                                    # chua: KEP vai ong tay ngay sau mep (phia vai) -> KEO CHAM ve phia vai -> MO -> nhac len -> do lai. Toi da "max" lan / tmax.
                                    V_ = B_["vuot"]; rv_ = int(V_.get("r", 1)); tv_ = V_.get("tay", "right")
                                    self.xo_de1_min = float(V_.get("de1_min", 0.30)); self.xo_arm_max = None
                                    kt_ = "T" if tv_ == "left" else "P"
                                    Sv_ = np.array([*B2_NGUOI["vai " + kt_][:2], float(TL_VAI_Z)]); Tv_ = np.array([*B2_NGUOI["ngon " + kt_][:2], float(XT_TAY[2])])
                                    Lv_ = float(np.linalg.norm(Tv_ - Sv_)); uv_ = (Sv_ - Tv_) / max(Lv_, 1e-6)      # uv_: huong dau ngon -> vai
                                    vx_ = getattr(self, "xo_vt", None)
                                    if vx_ is None or vx_.get("i") != (getattr(self, "xo_sau_dang", False), self.xo_i):
                                        vx_ = self.xo_vt = dict(i=(getattr(self, "xo_sau_dang", False), self.xo_i), pha="do", tp=t, tb=t, n=0, G=None, sau0=None)
                                    kv_ = t - vx_["tp"]
                                    if vx_["pha"] == "do":
                                        sm_, nd_, _ = do_sau_tay(obs, Sv_, Tv_)
                                        sau_ = None if sm_ is None else Lv_ - sm_                    # mep ong tay cach dau ngon (m)
                                        if vx_["sau0"] is None and sau_ is not None:
                                            vx_["sau0"] = sau_
                                        dat_ = sau_ is not None and sau_ >= float(V_.get("muc", 0.42))
                                        het_ = vx_["n"] >= int(V_.get("max", 6)) or t - vx_["tb"] > float(B_.get("tmax", 90.0))
                                        print(f"[VUOT] t={t:.1f} tay {kt_} lan {vx_['n'] + 1}: camera dau {nd_} diem vai -> mep ong tay cach dau ngon "
                                              f"{('%.2f' % sau_) if sau_ is not None else '?'} m (can >= {V_.get('muc', 0.42)}; luc dau {('%.2f' % vx_['sau0']) if vx_['sau0'] is not None else '?'})"
                                              f" -> {'DAT' if dat_ else ('HET LUOT/GIO' if het_ else 'vuot tiep')}", flush=True)
                                        self.events.append(f"B5_VUOT_{kt_}_{vx_['n'] + 1}")
                                        if dat_ or het_:
                                            self.xo_vt = None; self.xo_i += 1; self.xo_bd = None
                                        else:
                                            sk_ = (Lv_ - (sau_ if sau_ is not None else float(V_.get("sau_mac_dinh", 0.13)))) - float(V_.get("lui", 0.04))   # kep sau mep 4 cm (phia vai)
                                            sk_ = float(np.clip(sk_, float(V_.get("s_min", 0.12)), Lv_ - 0.05))
                                            Pv_ = Sv_ + (Tv_ - Sv_) * (sk_ / max(Lv_, 1e-6))
                                            vx_["G"] = Pv_ + np.array([0.0, 0.0, float(V_.get("tren", 0.04))])     # mat tren ong tay
                                            vx_["pha"], vx_["tp"] = "toi", t
                                    else:
                                        Gv_ = vx_["G"]; kd_ = float(V_.get("keo", 0.08))
                                        if vx_["pha"] == "toi":
                                            if kv_ < 0.2: a[rv_, 8] = -1.0
                                            if _toi(rv_, Gv_ + np.array([0.0, 0.0, 0.08])) < 0.03 or kv_ > 5.0:
                                                vx_["pha"], vx_["tp"] = "ha", t
                                        elif vx_["pha"] == "ha":
                                            if _toi(rv_, Gv_) < 0.02 or kv_ > 3.0:
                                                vx_["ug0"] = vai_giua_ngon(obs["rgb"][1 + rv_]); vx_["pha"], vx_["tp"] = "kep", t
                                        elif vx_["pha"] == "kep":
                                            _toi(rv_, Gv_)
                                            if kv_ < 0.2: a[rv_, 8] = 1.0
                                            if kv_ > 1.5:
                                                ug_ = vai_giua_ngon(obs["rgb"][1 + rv_]); ok_ = ug_ >= int(V_.get("ug_min", 450))
                                                print(f"[VUOT] t={t:.1f} tay {kt_} kep: co tay {ug_} diem vai giua 2 ngon (luc mo {vx_.get('ug0', 0)}) -> {'GIU' if ok_ else 'TRUOT -> bo, do lai'}", flush=True)
                                                vx_["pha"], vx_["tp"] = ("keo" if ok_ else "mo"), t
                                        elif vx_["pha"] == "keo":                  # keo CHAM doc tay ve phia vai (giu do cao theo duong tay)
                                            w_ = min(1.0, kv_ * float(V_.get("v", 0.02)) / max(kd_, 1e-6))
                                            cv_ = _toi(rv_, Gv_ + uv_ * kd_ * w_)
                                            if (w_ >= 1.0 and cv_ < 0.02) or kv_ > kd_ / float(V_.get("v", 0.02)) + 3.0:
                                                print(f"[VUOT] t={t:.1f} tay {kt_} keo xong {100 * kd_:.0f} cm (con {100 * cv_:.0f} cm)", flush=True)
                                                vx_["pha"], vx_["tp"] = "mo", t
                                        elif vx_["pha"] == "mo":
                                            Gm_ = Gv_ + uv_ * kd_
                                            if kv_ < 0.2: a[rv_, 8] = -1.0
                                            _toi(rv_, Gm_ + np.array([0.0, 0.0, 0.08 if kv_ > 0.6 else 0.0]))
                                            if kv_ > 1.8:
                                                vx_["n"] += 1; vx_["pha"], vx_["tp"] = "do", t
                                    lt = [self.b5_l0[0], self.b5_l0[1]]
                                    continue_xo_ = True
                                elif B_.get("giat") is not None:                     # 26/11 GIAT GIAT ONG TAY (thay: "lay 2 con robot giat giat cai ong tay, nguoi lam nhu nao robot lam y the")
                                    Q_ = B_["giat"]; self.xo_de1_min = -5.0
                                    zv_, zn_ = float(TL_VAI_Z), float(XT_TAY[2])
                                    tay_ = {0: (np.array([*B2_NGUOI["vai T"][:2], zv_]), np.array([*B2_NGUOI["ngon T"][:2], zn_])),
                                            1: (np.array([*B2_NGUOI["vai P"][:2], zv_]), np.array([*B2_NGUOI["ngon P"][:2], zn_]))}
                                    gx_ = getattr(self, "xo_gt", None)
                                    if gx_ is None or gx_.get("i") != (getattr(self, "xo_sau_dang", False), self.xo_i):
                                        gx_ = self.xo_gt = dict(i=(getattr(self, "xo_sau_dang", False), self.xo_i), pha="do", tp=t, tb=t, v=0, j=0, G={}, xong={0: False, 1: False})
                                    kg_ = t - gx_["tp"]
                                    def _diem(r__, s__):
                                        S__, T__ = tay_[r__]; L__ = float(np.linalg.norm(T__ - S__))
                                        return S__ + (T__ - S__) * (s__ / max(L__, 1e-6)), (S__ - T__) / max(L__, 1e-6)
                                    if gx_["pha"] == "do":                   # DO do sau 2 tay ao bang camera
                                        msg_ = []
                                        for r__ in (0, 1):
                                            sm_, n_, L_ = do_sau_tay(obs, *tay_[r__])
                                            gx_["xong"][r__] = gx_["xong"][r__] or (sm_ is not None and sm_ <= float(Q_.get("muc", 0.22)))
                                            sg_ = max(float(Q_.get("s_min", 0.14)), (sm_ if sm_ is not None else 0.40) - float(Q_.get("s_lui", 0.05)))
                                            P_, uv_ = _diem(r__, sg_)
                                            gx_["G"][r__] = (P_ + np.array([0.0, 0.0, float(Q_.get("nang", 0.03))]), uv_)
                                            msg_.append(f"tay {'TRAI' if r__ == 0 else 'PHAI'}: mep ong tay cach vai {('%.2f' % sm_) if sm_ is not None else '?'} m ({n_} diem) -> {'DAT' if gx_['xong'][r__] else 'gap o ' + ('%.2f' % sg_) + ' m'}")
                                        print(f"[GIAT] t={t:.1f} vong {gx_['v'] + 1}: " + " | ".join(msg_), flush=True)
                                        if all(gx_["xong"].values()) or gx_["v"] >= int(Q_.get("vong_max", 5)) or t - gx_["tb"] > float(B_.get("tmax", 120.0)):
                                            print(f"[GIAT] t={t:.1f} XONG ({'2 tay dat' if all(gx_['xong'].values()) else 'het luot/het gio'})", flush=True)
                                            self.xo_gt = None; self.xo_i += 1; self.xo_bd = None
                                        else:
                                            gx_["pha"], gx_["tp"], gx_["j"] = "toi", t, 0
                                    else:
                                        for r__ in (0, 1):
                                            if gx_["xong"][r__]:
                                                continue
                                            G__, uv_ = gx_["G"][r__]
                                            if gx_["pha"] == "toi":
                                                _toi(r__, G__ + np.array([0.0, 0.0, 0.07]))
                                                if kg_ < 0.2: a[r__, 8] = -1.0
                                            elif gx_["pha"] == "ha":
                                                _toi(r__, G__)
                                            elif gx_["pha"] == "kep":
                                                _toi(r__, G__)
                                                if kg_ < 0.2: a[r__, 8] = 1.0
                                            elif gx_["pha"] == "giat":           # giat ngan, nhanh ve phia vai, tung nac
                                                _toi(r__, G__ + uv_ * float(Q_.get("giat", 0.04)) * (gx_["j"] + 1))
                                            elif gx_["pha"] == "mo":
                                                _toi(r__, G__ + uv_ * float(Q_.get("giat", 0.04)) * int(Q_.get("lan", 3)) + np.array([0.0, 0.0, 0.07]))
                                                if kg_ < 0.2: a[r__, 8] = -1.0
                                        lim_ = {"toi": 4.0, "ha": 2.5, "kep": 1.0, "giat": float(Q_.get("t_giat", 0.8)), "mo": 1.2}[gx_["pha"]]
                                        if kg_ > lim_:
                                            if gx_["pha"] == "giat" and gx_["j"] + 1 < int(Q_.get("lan", 3)):
                                                gx_["j"] += 1; gx_["tp"] = t
                                            else:
                                                nx_ = {"toi": "ha", "ha": "kep", "kep": "giat", "giat": "mo", "mo": "do"}[gx_["pha"]]
                                                if nx_ == "do":
                                                    gx_["v"] += 1
                                                gx_["pha"], gx_["tp"] = nx_, t
                                    lt = [self.b5_l0[0], self.b5_l0[1]]
                                    continue_xo_ = True
                                elif B_.get("rung_keo") is not None:                 # 26/11 RUNG KEO: keo xuong tung nhip ngan + rung len-xuong de pha ma sat (nguoi dung + video thay)
                                    R_ = B_["rung_keo"]; self.xo_de1_min = -5.0
                                    self.xo_arm_max = None if R_.get("arm_max") is None else float(R_["arm_max"])
                                    H1_ = (-0.56, 0.0, -0.13); H0_ = (-0.02, -0.12, 0.11)
                                    rx_ = getattr(self, "xo_r", None)
                                    if rx_ is None or rx_.get("i") != (getattr(self, "xo_sau_dang", False), self.xo_i):
                                        rx_ = self.xo_r = dict(i=(getattr(self, "xo_sau_dang", False), self.xo_i), p=list(R_["bat_dau"]), n=0, tp=t, tb=t, len_=True)
                                        print(f"[RUNG] t={t:.1f} BAT DAU rung-keo tu {R_['bat_dau']} moi nhip {R_['buoc']}, bien do {R_.get('bien_do', 0.04)} (toi da {R_.get('max_nhip', 12)} nhip)", flush=True)
                                    f_, l_, z_ = rx_["p"]
                                    zr_ = z_ + (float(R_.get("bien_do", 0.04)) if rx_["len_"] else 0.0)
                                    _toi(1, _kn(M_, H1_[0] + f_, H1_[1] - l_, H1_[2] + zr_)); _toi(0, _kn(V_, H0_[0] + f_, H0_[1] + l_, H0_[2] + zr_))
                                    if t - rx_["tp"] > float(R_.get("nua_chu_ky", 0.6)):
                                        rx_["tp"] = t
                                        if rx_["len_"]:
                                            rx_["len_"] = False                  # xuong (giat)
                                        else:
                                            rx_["len_"] = True; rx_["n"] += 1
                                            rx_["p"] = [f_ + R_["buoc"][0], l_ + R_["buoc"][1], z_ + R_["buoc"][2]]
                                            xong_ = False
                                            if rx_["n"] % int(R_.get("nhin_moi", 3)) == 0:
                                                nda_ = da_quanh_dau(obs, _kn(V_, -0.02, -0.12, 0.11))
                                                xong_ = nda_ >= int(R_.get("da_min", 250))
                                                print(f"[RUNG] t={t:.1f} nhip {rx_['n']}: dich (f {f_:+.2f}, l {l_:.2f}, dz {z_:+.2f}) | camera dau {nda_} diem da quanh dau -> {'MAT LO (qua co ao)' if xong_ else 'chua'}", flush=True)
                                            if xong_ or rx_["n"] >= int(R_.get("max_nhip", 12)) or t - rx_["tb"] > float(B_.get("tmax", 60.0)):
                                                self.events.append("B5_XO_RUNG_XONG")
                                                self.xo_r = None; self.xo_i += 1; self.xo_bd = None
                                    lt = [self.b5_l0[0], self.b5_l0[1]]
                                    continue_xo_ = True
                                elif B_.get("keo_vong") is not None:                 # 26/11 KEO TUNG NAC + NHIN: 2 kep doi xung quanh dau, moi nac nhin mat da lo ra khoi co ao chua
                                    K_ = B_["keo_vong"]; self.xo_de1_min = -5.0
                                    H1_ = (-0.56, 0.0, -0.13); H0_ = (-0.02, -0.12, 0.11)   # tam dau so giua 2 dau ngon (R1) / so vai trai (R0)
                                    kx_ = getattr(self, "xo_k", None)
                                    if kx_ is None or kx_.get("i") != (getattr(self, "xo_sau_dang", False), self.xo_i):
                                        kx_ = self.xo_k = dict(i=(getattr(self, "xo_sau_dang", False), self.xo_i), p=list(K_["bat_dau"]), n=0, pha="di", tp=t, tb=t)
                                        print(f"[KEO] t={t:.1f} BAT DAU keo tung nac {K_['buoc']} tu {K_['bat_dau']} (toi da {K_.get('max_lan', 8)} nac)", flush=True)
                                    f_, l_, z_ = kx_["p"]
                                    T1_ = _kn(M_, H1_[0] + f_, H1_[1] - l_, H1_[2] + z_)
                                    T0_ = _kn(V_, H0_[0] + f_, H0_[1] + l_, H0_[2] + z_)
                                    c1_ = _toi(1, T1_); c0_ = _toi(0, T0_)
                                    if kx_["pha"] == "di" and ((c1_ < 0.04 and c0_ < 0.04) or t - kx_["tp"] > float(K_.get("t_nac", 4.0))):
                                        kx_["pha"], kx_["tp"] = "nhin", t
                                    elif kx_["pha"] == "nhin" and t - kx_["tp"] > float(K_.get("cho", 0.8)):
                                        nda_ = da_quanh_dau(obs, _kn(V_, -0.02, -0.12, 0.11))
                                        xong_ = nda_ >= int(K_.get("da_min", 250))
                                        print(f"[KEO] t={t:.1f} nac {kx_['n'] + 1}: dich (f {f_:+.2f}, l {l_:.2f}, dz {z_:+.2f}) con {100 * c1_:.0f}/{100 * c0_:.0f} cm"
                                              f" | camera dau thay {nda_} diem da quanh dau -> {'MAT DA LO RA (dau qua co ao)' if xong_ else 'chua'}", flush=True)
                                        kx_["n"] += 1
                                        if xong_ or kx_["n"] >= int(K_.get("max_lan", 8)) or t - kx_["tb"] > float(B_.get("tmax", 60.0)):
                                            self.events.append("B5_XO_KEO_XONG")
                                            self.xo_k = None; self.xo_i += 1; self.xo_bd = None
                                        else:
                                            kx_["p"] = [f_ + K_["buoc"][0], l_ + K_["buoc"][1], z_ + K_["buoc"][2]]
                                            kx_["pha"], kx_["tp"] = "di", t
                                    lt = [self.b5_l0[0], self.b5_l0[1]]
                                    continue_xo_ = True
                                elif B_.get("gap") is not None:                      # 26/11 GAP VAI CO CAMERA: nhin -> toi tren -> ha -> kep -> nhac 3 cm -> kiem (camera co tay) -> thu lai
                                    G_ = B_["gap"]; rg_ = int(G_.get("r", 1)); self.xo_arm_max = None
                                    self.xo_de1_min = None if G_.get("de1_min") is None else float(G_["de1_min"])
                                    Og_ = M_ if rg_ == 1 else V_
                                    gx_ = getattr(self, "xo_g", None)
                                    if gx_ is None or gx_.get("i") != (getattr(self, "xo_sau_dang", False), self.xo_i):
                                        gx_ = self.xo_g = dict(i=(getattr(self, "xo_sau_dang", False), self.xo_i), pha="nhin", tp=t, n=0, Q=None)
                                    goc_ = np.array(G_["goc"], dtype=float)
                                    if gx_["pha"] == "nhin":
                                        dl_ = 0.0 if gx_["n"] == 0 else (0.04 if gx_["n"] % 2 else -0.04) * ((gx_["n"] + 1) // 2)
                                        P0_ = _kn(Og_, goc_[0], goc_[1] + dl_, goc_[2])
                                        hg_ = None
                                        if G_.get("xa"):                    # "xa": chon diem vai XA NHAT ve phia robot nay (theo huong ngang nguoi)
                                            hg_ = (-1.0 if rg_ == 1 else 1.0) * np.array([ng_[0], ng_[1], 0.0])
                                        Q_, nq_ = tim_vai(obs, P0_, float(G_.get("R", 0.20)), G_.get("mau", "vai"), z_min=G_.get("z_min"), huong=hg_)
                                        gx_["Q"] = (Q_ if Q_ is not None else P0_) + np.array(G_.get("lech", [0.0, 0.0, -0.01]), dtype=float)
                                        print(f"[GAP] t={t:.1f} R{rg_} lan {gx_['n'] + 1}: du kien ({P0_[0]:.3f},{P0_[1]:.3f},{P0_[2]:.3f}) | camera thay {nq_} diem vai"
                                              f" -> dich ({gx_['Q'][0]:.3f},{gx_['Q'][1]:.3f},{gx_['Q'][2]:.3f}){'' if Q_ is not None else ' (KHONG THAY VAI, dung du kien)'}", flush=True)
                                        gx_["pha"], gx_["tp"] = "tren", t
                                    kg_ = t - gx_["tp"]
                                    Qg_ = gx_["Q"]
                                    gx_.setdefault("tb", t)
                                    if t - gx_["tb"] > float(B_.get("tmax", 40.0)):   # chong treo: het gio thi lam tiep
                                        print(f"[GAP] t={t:.1f} R{rg_} HET GIO {B_.get('tmax', 40.0)} s -> lam tiep", flush=True)
                                        self.xo_g = None; self.xo_i += 1; self.xo_bd = None
                                        gx_["pha"] = "xong"
                                    if gx_["pha"] == "tren":
                                        a[rg_, 8] = -1.0 if kg_ < 0.2 else a[rg_, 8]
                                        cg_ = _toi(rg_, Qg_ + np.array([0.0, 0.0, 0.07]))
                                        if cg_ < 0.03 or kg_ > float(G_.get("t_toi", 5.0)):
                                            gx_["pha"], gx_["tp"] = "ha", t
                                    elif gx_["pha"] == "ha":
                                        cg_ = _toi(rg_, Qg_)
                                        if kg_ > float(G_.get("t_ha", 3.0)) and cg_ >= float(G_.get("toi", 0.025)):
                                            print(f"[GAP] t={t:.1f} R{rg_} CHUA TOI cho kep: con {100 * cg_:.0f} cm sau {kg_:.1f} s -> van kep", flush=True)
                                        if cg_ < float(G_.get("toi", 0.025)) or kg_ > float(G_.get("t_ha", 3.0)):
                                            gx_["ug0"] = vai_giua_ngon(obs["rgb"][1 + rg_])     # vai giua 2 ngon LUC CON MO (de so sanh)
                                            gx_["pha"], gx_["tp"] = "kep", t
                                    elif gx_["pha"] == "kep":
                                        _toi(rg_, Qg_)
                                        if kg_ < 0.2:
                                            a[rg_, 8] = 1.0
                                        if kg_ > 1.0:
                                            gx_["pha"], gx_["tp"] = "nhac", t
                                    elif gx_["pha"] == "nhac":
                                        _toi(rg_, Qg_ + np.array([0.0, 0.0, 0.04]))
                                        if kg_ > 1.5:
                                            # KIEM 2 LOP: (1) camera co tay: vai van nam giua 2 ngon sau khi nhac (khong tut so voi luc mo)
                                            #             (2) camera dau: co vai ngay tai dau ngon kep (vai di LEN theo kep; truot thi vai o lai duoi 4 cm)
                                            ug_ = vai_giua_ngon(obs["rgb"][1 + rg_]); ug0_ = int(gx_.get("ug0", 0))
                                            Gk_ = np.array([float(g[rg_][0]), float(g[rg_][1]), float(zc[rg_])])
                                            n3_ = vai_quanh_kep(obs, Gk_)
                                            # 26/11 sua theo du lieu that (bo cham gripper_holding, xo20): GIU -> co tay 1197, 731; TRONG -> 0-255.
                                            # Camera dau KHONG thay duoc dau ngon (bi chinh kep/tay robot che: 0-12 diem du dang giu) -> chi ghi log, khong dung de quyet.
                                            lop1_ = ug_ >= int(G_.get("ug_min", 450))
                                            lop2_ = n3_ >= int(G_.get("n3_min", 30))
                                            ok_ = lop1_
                                            print(f"[GAP] t={t:.1f} R{rg_} lan {gx_['n'] + 1}: co tay {ug_} diem vai giua 2 ngon (luc mo {ug0_}) {'OK' if lop1_ else 'KHONG'}"
                                                  f" | camera dau {n3_} diem vai quanh dau ngon {'OK' if lop2_ else 'KHONG'} -> {'GIU DUOC' if ok_ else 'TRUOT'}", flush=True)
                                            if ok_ or gx_["n"] + 1 >= int(G_.get("thu", 3)):
                                                if not ok_:
                                                    print(f"[GAP] t={t:.1f} R{rg_} het {G_.get('thu', 3)} lan thu -> lam tiep (khong dung yen)", flush=True)
                                                self.xo_g = None; self.xo_i += 1; self.xo_bd = None
                                                if LUU_MOC:
                                                    self.hat_can = f"moc_xo_gap{rg_}"
                                            else:
                                                gx_["pha"], gx_["tp"] = "mo", t
                                    elif gx_["pha"] == "mo":
                                        _toi(rg_, Qg_ + np.array([0.0, 0.0, 0.08]))
                                        if kg_ < 0.2:
                                            a[rg_, 8] = -1.0
                                        if kg_ > 1.2:
                                            gx_["n"] += 1; gx_["pha"], gx_["tp"] = "nhin", t
                                    lt = [self.b5_l0[0], self.b5_l0[1]]
                                    continue_xo_ = True
                                else:
                                    continue_xo_ = False
                                if not continue_xo_:
                                    if self.xo_bd is None:                 # bat dau buoc: tinh muc tieu (the gioi), diem xuat phat
                                        self.xo_bd, self.xo_toi = t, None
                                        self.xo_T1 = None if B_.get("r1") is None else _kn(M_, *B_["r1"])
                                        if B_.get("r0") is not None:
                                            self.xo_T0 = _kn(V_, *B_["r0"])
                                        elif B_.get("r0_doi") is not None:
                                            q_ = B_["r0_doi"]
                                            self.xo_T0 = g0_ + np.array([q_[0] * fw_[0] + q_[1] * ng_[0], q_[0] * fw_[1] + q_[1] * ng_[1], q_[2]])
                                        else:
                                            self.xo_T0 = None
                                        if B_.get("tay0") is not None:          # 03/12 dich THEO TAY (dau ngon trai, camera) cho R0
                                            self.xo_T0 = diem_theo_tay("T", B_["tay0"])
                                        if B_.get("tay1") is not None:          # 03/12 dich THEO TAY (dau ngon phai, camera) cho R1
                                            self.xo_T1 = diem_theo_tay("P", B_["tay1"])
                                        if B_.get("song0") is not None:         # 03/12 dich THEO SONG TAY (depth tong quan) cho R0 / R1
                                            self.xo_T0 = diem_song_tay("T", B_["song0"])
                                        if B_.get("song1") is not None:
                                            self.xo_T1 = diem_song_tay("P", B_["song1"])
                                        if self.xo_T0 is not None and (getattr(self, "xo_ha", None) or {}).get(0):   # 03/12: da thay ao phu tay -> ha kep R0
                                            self.xo_T0 = self.xo_T0 - np.array([0.0, 0.0, float(self.xo_ha[0])])
                                        if self.xo_T1 is not None and (getattr(self, "xo_ha", None) or {}).get(1):   # 03/12: ha/nang kep R1 (sau song1/tay1 - sua loi mat xo_ha)
                                            self.xo_T1 = self.xo_T1 - np.array([0.0, 0.0, float(self.xo_ha[1])])
                                        if B_.get("z_tay") is not None:         # 03/12: 2 kep CUNG do cao = ban tay cao nhat (camera TAY_Z) + z_tay
                                            zc_ = float(max(TAY_Z["ngon"])) + float(B_["z_tay"])
                                            for T_ in (self.xo_T0, self.xo_T1):
                                                if T_ is not None:
                                                    T_[2] = zc_
                                        ha2_ = getattr(self, "xo_ha", None) or {0: 0.0, 1: 0.0}
                                        if B_.get("z_max") and self.xo_T0 is not None and self.xo_T1 is not None:   # 2 kep cung do cao = cao nhat cua 2 dich song tay (truoc nang/ha)
                                            zm_ = max(float(self.xo_T0[2]) + float(ha2_.get(0, 0.0)), float(self.xo_T1[2]) + float(ha2_.get(1, 0.0)))
                                            self.xo_T0[2] = zm_ - float(ha2_.get(0, 0.0)); self.xo_T1[2] = zm_ - float(ha2_.get(1, 0.0))
                                        if B_.get("z_tay") is not None:          # xo_ha (nang/ha) tinh lai SAU z_tay
                                            for r_, T_ in ((0, self.xo_T0), (1, self.xo_T1)):
                                                if T_ is not None:
                                                    T_[2] = T_[2] - float(ha2_.get(r_, 0.0))
                                        DM_ = B_.get("do_mep")                   # 03/12 (y 'held_adj'): DO mep vai dang cam (camera dau) 1 LAN -> dat mep ngang mat tren ban tay
                                        if DM_ is not None and not getattr(self, "xo_mep_xong", False):
                                            self.xo_mep_xong = True; mep_ = {0: 0.0, 1: 0.0}
                                            for r_, T_, g_ in ((0, self.xo_T0, g0_), (1, self.xo_T1, g1_)):
                                                if T_ is None:
                                                    continue
                                                off_ = vai_tren_kep(obs, g_, float(DM_.get("R", 0.06)))
                                                tay_ = float(diem_song_tay("T" if r_ == 0 else "P", (0.0, 0.0, 0.0))[2]) + float(DM_.get("muc", 0.0))
                                                if off_ is not None:
                                                    mep_[r_] = float(np.clip(T_[2] + off_ - tay_, -float(DM_.get("nang_max", 0.06)), float(DM_.get("ha_max", 0.06))))
                                                print(f"[MEP] t={t:.1f} R{r_}: mep vai {'-' if off_ is None else f'{100 * off_:+.1f}'} cm so dau ngon kep, dich kep z {T_[2]:.3f},"
                                                      f" mat tren tay {tay_:.3f} -> HA {100 * mep_[r_]:+.1f} cm cac buoc 'mep'", flush=True)
                                            self.xo_mep = mep_
                                        if B_.get("mep") and getattr(self, "xo_mep", None):
                                            if self.xo_T0 is not None:
                                                self.xo_T0 = self.xo_T0 - np.array([0.0, 0.0, self.xo_mep[0]])
                                            if self.xo_T1 is not None:
                                                self.xo_T1 = self.xo_T1 - np.array([0.0, 0.0, self.xo_mep[1]])
                                        for r_, k_l_, g_ in ((0, "len0", g0_), (1, "len1", g1_)):   # 03/12 (y 'reup'): LUI LEN + RA NGOAI tu cho kep dang dung
                                            if B_.get(k_l_) is not None:
                                                b_l_ = "T" if r_ == 0 else "P"
                                                ra_l_ = diem_song_tay(b_l_, (0.0, 0.01, 0.0)) - diem_song_tay(b_l_, (0.0, 0.0, 0.0)); ra_l_ = ra_l_ / max(np.linalg.norm(ra_l_), 1e-6)
                                                T_l_ = np.asarray(g_, float) + float(B_[k_l_][0]) * ra_l_ + np.array([0.0, 0.0, float(B_[k_l_][1])])
                                                if r_ == 0:
                                                    self.xo_T0 = T_l_
                                                else:
                                                    self.xo_T1 = T_l_
                                        if B_.get("xoa_chi_r"):
                                            self.xo_chi_r = None
                                        cr_ = getattr(self, "xo_chi_r", None)     # 03/12: lam lai CHI robot tay ho, robot kia DUNG GIU
                                        if B_.get("chi_r_ap") and cr_:
                                            if 0 not in cr_:
                                                self.xo_T0 = g0_.copy()
                                            if 1 not in cr_:
                                                self.xo_T1 = g1_.copy()
                                            print(f"[XO] t={t:.1f} buoc {self.xo_i + 1}: CHI R{sorted(cr_)} lam lai, robot kia giu yen", flush=True)
                                        self.xo_ket = {"best": np.inf, "tb": t}
                                        self.xo_S1, self.xo_S0 = g1_.copy(), g0_.copy()
                                        self.xo_w, self.xo_tw = 0.0, t          # 03/12 DI DEU: tien do chung bat dau lai moi buoc
                                        if B_.get("kep1") is not None:
                                            self.xo_kep1 = t
                                        if B_.get("kep0") is not None:
                                            self.xo_kep0 = t
                                        self.xo_de1_min = None if B_.get("de1_min") is None else float(B_["de1_min"])
                                        self.xo_vde = None if B_.get("vde") is None else float(B_["vde"])
                                        self.xo_arm_max = None if B_.get("arm_max") is None else float(B_["arm_max"])
                                        self.xo_lift_max = None if B_.get("lift_max") is None else float(B_["lift_max"])
                                        if B_.get("w0_pitch") is not None:      # 25/11: ngua co tay R0 (nhu QD) de kep len cao hon dinh dau
                                            self.w_mang[0] = np.array(self.w_mang[0], dtype=float); self.w_mang[0][1] = float(B_["w0_pitch"])
                                        for r_w_, k_w_ in ((0, "w0"), (1, "w1")):   # 01/12: co tay [yaw, pitch, roll] theo buoc (so cong khai teleop lai4), null = giu
                                            if B_.get(k_w_) is not None:
                                                w_n_ = np.array(self.w_mang[r_w_], dtype=float)
                                                for j_w_, v_w_ in enumerate(B_[k_w_]):
                                                    if v_w_ is not None:
                                                        w_n_[j_w_] = float(v_w_)
                                                self.w_mang[r_w_] = w_n_
                                                print(f"[XO] t={t:.1f} co tay R{r_w_} -> {np.round(w_n_, 2).tolist()} (dang {np.round(JP[r_w_, 8:11], 2).tolist()})", flush=True)
                                        if B_.get("yaw0_nguoi") is not None:   # 25/11: quay DE R0 theo huong mat nguoi + goc (do, duong = sang trai nguoi)
                                            ay_ = np.radians(float(B_["yaw0_nguoi"]))
                                            hy_ = np.cos(ay_) * np.asarray(fw_[:2], dtype=float) + np.sin(ay_) * np.asarray(ng_[:2], dtype=float)
                                            self.giu_yaw[0] = float(np.arctan2(hy_[1], hy_[0]))
                                            print(f"[XO] t={t:.1f} quay de R0 -> yaw {np.degrees(self.giu_yaw[0]):.1f} (dang {np.degrees(yaw[0]):.1f})", flush=True)
                                        print(f"[XO] t={t:.1f} BUOC {self.xo_i + 1}/{len(DS_)} {B_.get('ten', '')}: R1 -> {None if self.xo_T1 is None else np.round(self.xo_T1, 3).tolist()} "
                                              f"R0 -> {None if self.xo_T0 is None else np.round(self.xo_T0, 3).tolist()} v {B_.get('v', 0.1)}", flush=True)
                                        self.events.append(f"B5_XO_{self.xo_i + 1:02d}")
                                        if B_.get("luu") and LUU_MOC:
                                            self.luu_moc(str(B_["luu"]))       # 24/11: moc truoc buoc xo tay phai de thu nhanh
                                    if B_.get("kep1") is not None and t - getattr(self, "xo_kep1", -9.0) < 0.2:
                                        a[1, 8] = float(B_["kep1"])         # +1 dong / -1 mo kep R1
                                    if B_.get("kep0") is not None and t - getattr(self, "xo_kep0", -9.0) < 0.2:
                                        a[0, 8] = float(B_["kep0"])         # 25/11: +1 dong / -1 mo kep R0
                                    v_ = float(B_.get("v", 0.10))
                                    kb_ = t - self.xo_bd
                                    if TL_W1 is not None:                   # co tay R1 nhu teleop (-0.3, -0.1, -1.1); buoc co "w1_yaw" thi doi yaw
                                        w_ = list(TL_W1)
                                        if B_.get("w1_yaw") is not None:
                                            w_[0] = float(B_["w1_yaw"])
                                        self.w_mang[1] = np.array(w_, dtype=float)
                                    c_ = []
                                    for r_ in (0, 1):                       # 25/11 "de0"/"de1": DE robot toi (f,l) so giua 2 dau ngon, "yaw0"/"yaw1" (do so huong mat nguoi, duong = sang trai)
                                        if B_.get(f"de{r_}") is None:
                                            continue
                                        f_, l_ = B_[f"de{r_}"]
                                        P_ = M_[:2] + f_ * np.asarray(fw_[:2], dtype=float) + l_ * np.asarray(ng_[:2], dtype=float)
                                        self.giu_P[r_] = P_
                                        if B_.get(f"yaw{r_}") is not None:
                                            ay_ = np.radians(float(B_[f"yaw{r_}"]))
                                            hy_ = np.cos(ay_) * np.asarray(fw_[:2], dtype=float) + np.sin(ay_) * np.asarray(ng_[:2], dtype=float)
                                            self.giu_yaw[r_] = float(np.arctan2(hy_[1], hy_[0]))
                                        if B_.get(f"arm{r_}") is not None:
                                            self.b5_arm[r_] = float(B_[f"arm{r_}"])
                                        if B_.get(f"lift{r_}") is not None:
                                            self.b5_l0[r_] = float(B_[f"lift{r_}"])
                                        dy_ = abs(float(wrap(self.giu_yaw[r_] - yaw[r_])))
                                        c_.append((dy_ < 0.15, float(np.hypot(*(P_ - BP[r_, :2])))))
                                    ds_ = [(r_, T_, S_) for r_, T_, S_ in ((1, self.xo_T1, self.xo_S1), (0, None if getattr(self, 'xo_khoa0', None) is not None else self.xo_T0, self.xo_S0)) if T_ is not None]
                                    if DI_DEU and len(ds_) == 2:              # 03/12 DI DEU (y 'carrot chung'): 1 tien do chung cho 2 kep, chi tien khi CA 2 kep theo kip (tre < DI_DEU_TRE)
                                        Lm_ = max(float(np.linalg.norm(T_ - S_)) for _, T_, S_ in ds_)
                                        gg_ = {0: g0_, 1: g1_}
                                        w0_ = float(getattr(self, "xo_w", 0.0))
                                        tre_ = max(float(np.linalg.norm(gg_[r_] - (S_ + w0_ * (T_ - S_)))) for r_, T_, S_ in ds_)
                                        dt_ = max(0.0, t - float(getattr(self, "xo_tw", t)))
                                        self.xo_tw = t
                                        if tre_ < DI_DEU_TRE:
                                            self.xo_w = 1.0 if Lm_ < 1e-6 else min(1.0, w0_ + v_ * dt_ / Lm_)
                                        for r_, T_, S_ in ds_:
                                            c_.append((self.xo_w >= 1.0, _toi(r_, S_ + self.xo_w * (T_ - S_))))
                                        if int(t * 2) != int((t - 0.06) * 2):
                                            print(f"[DEU] t={t:.1f} tien do chung {100 * self.xo_w:.0f}% | tre {100 * tre_:.1f} cm{' (CHO)' if tre_ >= DI_DEU_TRE else ''}", flush=True)
                                    else:
                                        for r_, T_, S_ in ds_:
                                            L_ = float(np.linalg.norm(T_ - S_))
                                            w_ = 1.0 if L_ < 1e-6 else min(1.0, v_ * kb_ / L_)
                                            c_.append((w_ >= 1.0, _toi(r_, S_ + w_ * (T_ - S_))))
                                    if B_.get("cho_de"):                       # 01/12: CHO DE TOI cho khoa (<= cho_de_tol) moi xong buoc (de khong cat goc, 2 ben deu nhau)
                                        for r_ in (0, 1):
                                            kd_ = (getattr(self, "khoa_de", None) or {}).get(r_)
                                            if kd_ is not None:
                                                de_dich_ = np.asarray(self.giu_P[r_], float) if KHOA_DE_MEM > 0 else np.asarray(kd_[0], float)   # 03/12: khoa mem -> so voi cho da doi
                                                dd_ = float(np.hypot(*(de_dich_ - BP[r_, :2])))
                                                c_.append((dd_ < float(B_.get("cho_de_tol", 0.05)), 0.0))
                                    toi_ = all(ok_ and cc_ < XO_TOL for ok_, cc_ in c_) if c_ else kb_ > float(B_.get("giu", 1.0))
                                    if toi_ and self.xo_toi is None:
                                        self.xo_toi = t
                                    if int(t * 2) != int((t - 0.06) * 2):
                                        print(f"[XO] t={t:.1f} buoc {self.xo_i + 1} ({B_.get('ten', '')}) k {kb_:.1f}: con " + ", ".join(f"{100 * cc_:.0f} cm" for _, cc_ in c_)
                                              + f" | kep1 ({g1_[0]:.3f},{g1_[1]:.3f},{g1_[2]:.3f}) arm1 {arm[1]:.2f} kep0 ({g0_[0]:.3f},{g0_[1]:.3f},{g0_[2]:.3f}) dinh {getattr(self, 'r_dinh', None)}", flush=True)
                                    lam_lai_ = False; on_ = False
                                    KN_ = B_.get("ket_nang")                    # 03/12 (y 'stall'): KET (khong tien them) -> NANG ca 2 kep 3 cm, lam lai buoc
                                    if KN_ is not None and self.xo_toi is None and ds_:
                                        gg2_ = {0: g0_, 1: g1_}
                                        dd_ = max(float(np.linalg.norm(gg2_[r_] - T_)) for r_, T_, _ in ds_)
                                        kt_ = getattr(self, "xo_ket", None) or {"best": np.inf, "tb": t}; self.xo_ket = kt_
                                        if dd_ < kt_["best"] - float(KN_.get("tien", 0.005)):
                                            kt_["best"], kt_["tb"] = dd_, t
                                        elif t - kt_["tb"] > float(KN_.get("t", 2.0)):
                                            chua_ = not all(ok_ for ok_, _ in c_)
                                            ha_ = getattr(self, "xo_ha", None) or {0: 0.0, 1: 0.0}
                                            bu_ = float(KN_.get("buoc", 0.03)); tran_ = float(KN_.get("nang_max", 0.09))
                                            het_tam_ = [r_ for r_, _, _ in ds_ if float(arm[r_]) < float(KN_.get("arm_min", 0.05)) or float(arm[r_]) > float(KN_.get("arm_max", 0.48))]
                                            if het_tam_:                         # 03/12: tay robot het tam (thu het / duoi het) -> KHONG phai vuong tay -> khong nang, di tiep
                                                kt_["tb"] = t
                                                if int(t * 2) != int((t - 0.06) * 2):
                                                    print(f"[KET] t={t:.1f} buoc {self.xo_i + 1}: khong tien nhung tay robot R{het_tam_} het tam (arm {[round(float(arm[r_]), 2) for r_ in het_tam_]}) -> khong nang", flush=True)
                                            elif chua_ and -min(ha_.get(0, 0.0), ha_.get(1, 0.0)) < tran_ - 1e-6:
                                                for r_ in (0, 1):
                                                    ha_[r_] = max(ha_.get(r_, 0.0) - bu_, -tran_)
                                                self.xo_ha = ha_; lam_lai_ = True
                                                print(f"[KET] t={t:.1f} buoc {self.xo_i + 1}: {KN_.get('t', 2.0)} s khong tien (con {100 * dd_:.0f} cm) -> NANG ca 2 kep,"
                                                      f" tong nang R0 {-100 * ha_[0]:.0f} cm R1 {-100 * ha_[1]:.0f} cm, lam lai buoc", flush=True)
                                                self.events.append("B5_XO_KET_NANG")
                                            elif not chua_:                      # 03/12: chi xong som khi da di HET duong; chua het -> di tiep toi tmax
                                                on_ = True
                                                print(f"[KET] t={t:.1f} buoc {self.xo_i + 1}: dung yen {KN_.get('t', 2.0)} s (con {100 * dd_:.0f} cm) -> xong buoc", flush=True)
                                            else:
                                                kt_["tb"] = t
                                    if lam_lai_:
                                        self.xo_bd = None
                                    xong_ = not lam_lai_ and ((self.xo_toi is not None and t - self.xo_toi >= float(B_.get("giu", 0.5))) or kb_ > float(B_.get("tmax", 10.0)) or on_)
                                    if xong_:
                                        print(f"[XO] t={t:.1f} XONG BUOC {self.xo_i + 1} ({B_.get('ten', '')}) sau {kb_:.1f} s{' (HET GIO)' if self.xo_toi is None else ''}: "
                                              + ", ".join(f"con {100 * cc_:.0f} cm" for _, cc_ in c_), flush=True)
                                        if LUU_MOC:
                                            self.hat_can = f"moc_xo_{self.xo_i + 1:02d}"      # CHI KHI PHAT TRIEN: hat ao de do (cong_cu/do_ong_tay.py)
                                            if GHI_CAM_CO_TAY and getattr(self, "dir", None):   # 02/12 CHI GHI: rgb+depth 2 camera co tay cung luc luu hat -> tim nguong depth
                                                try:
                                                    np.savez_compressed(os.path.join(self.dir, f"cam_xo_{self.xo_i + 1:02d}.npz"), t=t,
                                                                        rgb=np.asarray(rgb)[1:5, ..., :3].astype(np.uint8),   # 02/12: 1,2 co tay + 3,4 DAU
                                                                        depth=np.asarray(obs["depth"])[1:5].astype(np.float32) if "depth" in obs else np.zeros(0),
                                                                        ov_rgb=np.asarray(rgb)[0, ..., :3].astype(np.uint8),    # 03/12: + camera TONG QUAN (kiem tay trong ao bang depth)
                                                                        ov_depth=np.asarray(obs["depth"])[0].astype(np.float32) if "depth" in obs else np.zeros(0),
                                                                        ov_valid=np.asarray(obs["depth_valid"])[0] if "depth_valid" in obs else np.zeros(0),
                                                                        base=BP.copy(), jp=JP.copy())
                                                except Exception as e_:
                                                    print(f"[GHI_CAM] loi {e_!r}", flush=True)
                                        TL_ = B_.get("thu_lai")                  # 29/11 THU LAI (retry): chua toi dich (con > "cach" m) -> ve buoc "ve"; qua "max" lan -> "bo"
                                        con_ = max((cc_ for _, cc_ in c_), default=0.0)
                                        di2_ = self.xo_i + 1
                                        if TL_ is not None and con_ > float(TL_.get("cach", 0.05)):
                                            dtl_ = getattr(self, "xo_thu_dem", {}); ktl_ = (getattr(self, "xo_sau_dang", False), self.xo_i)
                                            dtl_[ktl_] = dtl_.get(ktl_, 0) + 1; self.xo_thu_dem = dtl_
                                            nh_ = TL_.get("ve") if dtl_[ktl_] <= int(TL_.get("max", 2)) else TL_.get("bo")
                                            DSn_ = [b_.get("nhan") for b_ in DS_]
                                            if nh_ in DSn_:
                                                di2_ = DSn_.index(nh_)
                                            print(f"[THU LAI] t={t:.1f} buoc {self.xo_i + 1}: con {100 * con_:.0f} cm > {100 * float(TL_.get('cach', 0.05)):.0f} cm"
                                                  f" -> sang buoc {di2_ + 1} ({nh_}) [lan {dtl_[ktl_]}]", flush=True)
                                            self.events.append("B5_XO_THU_LAI")
                                        KP_ = B_.get("kiem_phu")               # 03/12 AO PHU LEN TAY (camera dau) -> ha kep robot do + quay lai buoc "ve"
                                        if KP_ is not None and di2_ == self.xo_i + 1:
                                            for r_ in KP_.get("r", [0, 1]):
                                                n_ = vai_tren_tay(obs, "T" if r_ == 0 else "P", float(KP_.get("R", 0.06)))
                                                dkp_ = getattr(self, "xo_phu_dem", {}); kk_ = (self.xo_i, r_)
                                                phu_ = n_ >= int(KP_.get("nguong", 300))
                                                print(f"[PHU] t={t:.1f} buoc {self.xo_i + 1} R{r_}: vai TREN cang tay {n_} diem -> {'AO PHU' if phu_ else 'ok'}", flush=True)
                                                if phu_ and dkp_.get(kk_, 0) < int(KP_.get("max", 2)):
                                                    dkp_[kk_] = dkp_.get(kk_, 0) + 1; self.xo_phu_dem = dkp_
                                                    ha_ = getattr(self, "xo_ha", None) or {0: 0.0, 1: 0.0}
                                                    ha_[r_] = ha_.get(r_, 0.0) + float(KP_.get("ha", 0.05)); self.xo_ha = ha_
                                                    DSn_ = [b_.get("nhan") for b_ in DS_]
                                                    if KP_.get("ve") in DSn_:
                                                        di2_ = DSn_.index(KP_["ve"])
                                                    print(f"[PHU] t={t:.1f} R{r_} HA kep them -> tong {100 * ha_[r_]:.0f} cm, quay lai buoc {di2_ + 1} ({KP_.get('ve')}) [lan {dkp_[kk_]}]", flush=True)
                                                    self.events.append("B5_XO_PHU")
                                                    break
                                        KT_ = B_.get("kiem_tay")               # 03/12 VONG KIN XO TAY (camera dau): ao PHU tay -> HA kep; tay HO -> NANG kep; quay lai "ve"
                                        if KT_ is not None and di2_ == self.xo_i + 1:
                                            doi_ = False
                                            sa_, sb_ = KT_.get("s", [0.04, 0.161])
                                            chi_nang_ = bool(KT_.get("chi_nang", False)); ho_r_ = []
                                            dkt_ = getattr(self, "xo_kt_dem", {}); kd_ = (self.xo_i, "ca") if KT_.get("ca_hai") else None
                                            self.xo_chi_r = None
                                            for r_ in KT_.get("r", [0, 1]):
                                                ben_ = "T" if r_ == 0 else "P"
                                                n_ = vai_tren_tay(obs, ben_, float(KT_.get("R", 0.06)))
                                                nh_ = nhan_song_tay(obs, ben_, S=tuple(np.arange(float(sa_), float(sb_), 0.02)))
                                                thay_ = [c_ for c_ in nh_ if c_ in "poT"]
                                                ho_ = len(thay_) >= 3 and sum(c_ == "o" for c_ in thay_) >= float(KT_.get("ti_le_ho", 0.5)) * len(thay_)
                                                phu_ = (not chi_nang_) and n_ >= int(KT_.get("nguong_phu", 300))
                                                lam_ = "ok"
                                                k_ = kd_ if kd_ is not None else (self.xo_i, r_)
                                                if ho_:
                                                    ho_r_.append(r_)
                                                if (phu_ or ho_) and kd_ is None and dkt_.get(k_, 0) < int(KT_.get("max", 3)):
                                                    dkt_[k_] = dkt_.get(k_, 0) + 1; self.xo_kt_dem = dkt_
                                                    ha_ = getattr(self, "xo_ha", None) or {0: 0.0, 1: 0.0}
                                                    bu_ = float(KT_.get("buoc", 0.03))
                                                    ha_[r_] = ha_.get(r_, 0.0) + (bu_ if phu_ else -bu_); self.xo_ha = ha_
                                                    lam_ = ("HA" if phu_ else "NANG") + f" kep -> tong ha {100 * ha_[r_]:+.0f} cm [lan {dkt_[k_]}]"
                                                    doi_ = True
                                                    self.xo_chi_r = (getattr(self, "xo_chi_r", None) or set()) | {r_}
                                                elif (phu_ or ho_) and kd_ is None:
                                                    lam_ = "het luot sua"
                                                print(f"[KIEM TAY] t={t:.1f} buoc {self.xo_i + 1} R{r_} tay {ben_}: vai tren cang tay {n_} | song tay s {100 * float(sa_):.0f}..{100 * float(sb_):.0f} cm {nh_}"
                                                      f" -> {'AO PHU' if phu_ else ('HO' if ho_ else 'co vai')} -> {lam_}", flush=True)
                                            if kd_ is not None and ho_r_:        # 03/12 (y 'pair retry'): 1 tay HO -> CA 2 kep nang cung luc
                                                if dkt_.get(kd_, 0) < int(KT_.get("max", 3)):
                                                    dkt_[kd_] = dkt_.get(kd_, 0) + 1; self.xo_kt_dem = dkt_
                                                    ha_ = getattr(self, "xo_ha", None) or {0: 0.0, 1: 0.0}
                                                    for r_ in (0, 1):
                                                        ha_[r_] = ha_.get(r_, 0.0) - float(KT_.get("buoc", 0.02))
                                                    self.xo_ha = ha_; doi_ = True; self.xo_chi_r = None
                                                    print(f"[KIEM TAY] t={t:.1f} tay HO o R{ho_r_} -> NANG CA 2 kep {100 * float(KT_.get('buoc', 0.02)):.0f} cm (tong nang R0 {-100 * ha_[0]:.0f}, R1 {-100 * ha_[1]:.0f} cm) [lan {dkt_[kd_]}]", flush=True)
                                                else:
                                                    print(f"[KIEM TAY] t={t:.1f} tay R{ho_r_} VAN HO sau {KT_.get('max', 3)} lan -> {'DUNG (khong keo tiep)' if KT_.get('dung') else 'lam tiep'}", flush=True)
                                                    if KT_.get("dung"):
                                                        DSn_ = [b_.get("nhan") for b_ in DS_]
                                                        if KT_["dung"] in DSn_:
                                                            di2_ = DSn_.index(KT_["dung"])
                                            if doi_:
                                                DSn_ = [b_.get("nhan") for b_ in DS_]
                                                if KT_.get("ve") in DSn_:
                                                    di2_ = DSn_.index(KT_["ve"])
                                                print(f"[KIEM TAY] t={t:.1f} quay lai buoc {di2_ + 1} ({KT_.get('ve')})", flush=True)
                                                self.events.append("B5_XO_KIEM_TAY")
                                        if di2_ == self.xo_i + 1:                  # 03/12 buoc "chi_khi_ve" (vd lui len 'reup') chi chay khi duoc quay ve
                                            while di2_ < len(DS_) and DS_[di2_].get("chi_khi_ve"):
                                                di2_ += 1
                                        self.xo_i = di2_
                                        self.xo_bd = None
                        elif self.xt_pha == "B5_TL_DAY" and B5_XO and not B5_TL:   # nap moc_tl_vao_cho (luu o B5_TL_DAY) ma json la b5_xo -> sang XO
                            print(f"[XO] t={t:.1f} nap moc o B5_TL_DAY, json b5_xo -> bat dau xo ong tay theo quy tac", flush=True)
                            self.xt_pha, self.xt_t0 = "B5_XO_BUOC", t
                            self.xo_i, self.xo_bd = 0, None
                        elif self.xt_pha == "B5_TL_DAY":               # theo moc thoi gian teleop
                            tau_ = k / max(TL_K, 1e-3)
                            r1k_ = TL_R1 + (TL_R1_KET if TL_KET else [])
                            q1_ = _noi(r1k_, tau_)
                            if TL_KET and TL_R1_KEP <= tau_ < TL_R1_KEP + 0.2:
                                a[1, 8] = 1.0                       # R1 kep vat truoc
                            q1_ = np.array([q1_[0] * (TL_SAU if q1_[0] < 0 else 1.0), q1_[1], q1_[2] + TL_DZ])
                            if TL_W1 is not None:
                                w_ = list(TL_W1)
                                if TL_W1_YAW:
                                    w_[0] = float(_noi([(x[0], x[1]) for x in TL_W1_YAW], tau_)[0])
                                self.w_mang[1] = np.array(w_, dtype=float)
                            c1_ = _toi(1, _kn(M_, *q1_))
                            r0k_ = [(tt_, *(self.tl_R0_0 if v_ is None else _kn(V_, *v_))) for tt_, v_ in TL_R0 + (TL_R0_KET if TL_KET else [])]
                            c0_ = _toi(0, _noi(r0k_, tau_))
                            if int(t * 2) != int((t - 0.06) * 2):
                                print(f"[TL] t={t:.1f} tau {tau_:.1f}: R1 dich (f {q1_[0]:+.2f} l {q1_[1]:+.2f} dz {q1_[2]:+.2f}) con {100 * c1_:.0f} cm "
                                      f"kep1 ({g[1][0]:.3f},{g[1][1]:.3f},{zc[1]:.3f}) arm1 {arm[1]:.2f} | R0 con {100 * c0_:.0f} cm kep0 ({g[0][0]:.3f},{g[0][1]:.3f},{zc[0]:.3f}) "
                                      f"dinh {getattr(self, 'r_dinh', None)}", flush=True)
                            if LUU_MOC and int(tau_) != int(max(0.0, tau_ - 0.06)):
                                self.hat_can = f"moc_tl_{int(tau_):02d}"
                            for ta_ in TL_ANH:                          # chup anh camera o vai moc (json "tl_anh", anh_chi co "B5_TL_A")
                                if tau_ - 0.06 < ta_ <= tau_:
                                    self.events.append(f"B5_TL_A{int(round(ta_)):02d}")
                            if TL_KET and tau_ >= TL_R1_KET[-1][0] + 2.0:
                                print(f"[TL] t={t:.1f} XONG DOAN KET (keo xuong 2 phia) -> DUNG", flush=True)
                                self.events.append("B5_TL_KET_XONG")
                                self.tl_xong = True
                                self.xt_pha, self.xt_t0 = "B5_DUNG", t
                            elif not TL_KET and tau_ >= TL_R1[-1][0] + 1.0:
                                print(f"[TL] t={t:.1f} XONG DAY -> QD (R1 rut arm)", flush=True)
                                self.events.append("B5_TL_XONG")
                                self.tl_xong = True
                                self.b5_arm[1] = 0.05
                                self.giu_P = [BP[0, :2].copy(), BP[1, :2].copy()]
                                self.b5_l0 = [float(lift[0]), float(lift[1])]
                                self.b5_P0[0] = BP[0, :2].copy()
                                self.xt_pha, self.xt_t0 = "B5_DI", t
                        lt = [self.b5_l0[0], self.b5_l0[1]]
                    elif self.xt_pha.startswith("B5_OT_") or (B5_OT and OT_TAY and self.xt_pha == "B5_DI" and not getattr(self, "ot_xong", False)):
                        # 21/11 R1 keo ong tay trum qua ban tay (co ma sat). Bat dau o B5_DI (moc_r1_day luu SAU khi da chuyen sang B5_DI).
                        if self.xt_pha == "B5_DI":
                            self.ot_i, self.ot_ds, self.ot_j = 0, None, 0
                            print(f"[OT] t={t:.1f} BAT DAU KEO ONG TAY: {len(OT_TAY)} tay | kep1 ({g[1][0]:.3f},{g[1][1]:.3f},{zc[1]:.3f}) arm1 {arm[1]:.3f} lift1 {lift[1]:.3f}", flush=True)
                            self.events.append("B5_OT_BAT_DAU")
                            self.xt_pha, self.xt_t0 = "B5_OT_DI", t
                        e1_ = np.array([np.cos(yaw[1]), np.sin(yaw[1])])
                        p1_ = np.array([-np.sin(yaw[1]), np.cos(yaw[1])])
                        g1_ = np.array([float(g[1][0]), float(g[1][1]), float(zc[1])])
                        self.giu_P[0] = self.giu_P[0] if getattr(self, "giu_P", None) is not None else BP[0, :2].copy()
                        if self.ot_ds is None:                          # lap danh sach buoc cho tay ot_i
                            if self.ot_i >= len(OT_TAY):
                                print(f"[OT] t={t:.1f} XONG HET {len(OT_TAY)} tay -> QD (R1 arm {OT_ARM_RUT})", flush=True)
                                self.events.append("B5_OT_XONG")
                                self.ot_xong = True
                                self.b5_P0[0] = BP[0, :2].copy()
                                self.b5_arm[1] = OT_ARM_RUT
                                self.giu_P[1] = BP[1, :2].copy()
                                self.b5_l0[1] = float(lift[1])
                                self.xt_pha, self.xt_t0 = "B5_DI", t
                            else:
                                T_ = OT_TAY[self.ot_i]
                                K_ = np.array(T_["kep"], dtype=float)
                                tp_, el_ = np.array(T_["tip"], dtype=float), np.array(T_["el"], dtype=float)
                                u_ = (el_ - tp_) / np.linalg.norm(el_ - tp_)
                                up_ = np.array([0.0, 0.0, 1.0]) - u_[2] * u_
                                up_ /= np.linalg.norm(up_)
                                rut_ = g1_ + np.array([0.0, 0.0, OT_NANG])
                                rut_[:2] -= max(0.0, arm[1] - OT_ARM_RUT) * e1_
                                ds_ = [("di", g1_ + np.array([0.0, 0.0, OT_NANG]), OT_V_DI, "nang"),
                                       ("di", rut_, OT_V_DI, "rut arm"),
                                       ("di", K_ + np.array([0.0, 0.0, OT_NANG]), OT_V_DI, "tren diem kep"),
                                       ("di", K_, OT_V_DI / 2, "ha toi diem kep"),
                                       ("kep", None, 0.0, "dong kep"),
                                       ("di", tp_ + OT_A[0] * u_ + OT_V_DUOI * up_, OT_V_KEO, "keo vanh ra truoc dau ngon"),
                                       ("di", tp_ + OT_A[1] * u_ + OT_V_DUOI * up_, OT_V_KEO, "keo doc tay qua co tay"),
                                       ("mo", None, 0.0, "mo kep"),
                                       ("di", tp_ + OT_A[1] * u_ + (OT_V_DUOI - 0.06) * up_, OT_V_DI / 2, "lui xuong khoi tay"),]
                                self.ot_ds, self.ot_j, self.ot_C, self.ot_tb = ds_, 0, g1_.copy(), t
                                print(f"[OT] t={t:.1f} TAY {self.ot_i + 1}: kep {np.round(K_, 3).tolist()} dau ngon {np.round(tp_, 3).tolist()} huong tay {np.round(u_, 2).tolist()}", flush=True)
                        if self.ot_ds is not None:
                            lo_, P_, v_, ten_ = self.ot_ds[self.ot_j]
                            kb_ = t - self.ot_tb
                            xong_ = False
                            if lo_ == "di":
                                dtc_ = max(0.0, t - getattr(self, "ot_tp", t))
                                dC_ = P_ - self.ot_C
                                nC_ = float(np.linalg.norm(dC_))
                                if nC_ > 1e-6:
                                    self.ot_C = self.ot_C + dC_ * min(1.0, v_ * dtc_ / nC_)
                                d_ = self.ot_C - g1_
                                self.b5_arm[1] = float(np.clip(arm[1] + float(d_[:2] @ e1_), 0.0, 0.50))
                                self.giu_P[1] = BP[1, :2] + float(d_[:2] @ p1_) * p1_
                                self.b5_l0[1] = float(np.clip(lift[1] + d_[2], 0.15, 1.10))
                                lt[1] = self.b5_l0[1]
                                con_ = float(np.linalg.norm(P_ - g1_))
                                xong_ = (float(np.linalg.norm(P_ - self.ot_C)) < 1e-3 and con_ < 0.03) or kb_ > float(np.linalg.norm(P_ - g1_)) / max(v_, 1e-3) + 12.0 and kb_ > 15.0
                            elif lo_ == "kep":
                                if kb_ < 0.2:
                                    a[1, 8] = 1.0
                                xong_ = kb_ > 1.5
                            elif lo_ == "mo":
                                if kb_ < 0.2:
                                    a[1, 8] = -1.0
                                xong_ = kb_ > 1.2
                            self.ot_tp = t
                            if int(t * 4) % 4 == 0 and lo_ == "di":
                                print(f"[OT] t={t:.1f} tay {self.ot_i + 1} buoc {self.ot_j + 1}/{len(self.ot_ds)} ({ten_}): kep1 ({g1_[0]:.3f},{g1_[1]:.3f},{g1_[2]:.3f}) "
                                      f"dich ({P_[0]:.3f},{P_[1]:.3f},{P_[2]:.3f}) con {100 * float(np.linalg.norm(P_ - g1_)):.1f} cm | arm1 {arm[1]:.3f} lift1 {lift[1]:.3f} "
                                      f"dinh {(getattr(self, 'r_dinh', None) or [None, None])[1]}", flush=True)
                            if xong_:
                                print(f"[OT] t={t:.1f} tay {self.ot_i + 1} XONG buoc {self.ot_j + 1} ({ten_}) sau {kb_:.1f} s: kep1 ({g1_[0]:.3f},{g1_[1]:.3f},{g1_[2]:.3f}) "
                                      f"dinh {(getattr(self, 'r_dinh', None) or [None, None])[1]}", flush=True)
                                self.events.append(f"B5_OT_T{self.ot_i + 1}_{self.ot_j + 1}")
                                if LUU_MOC:
                                    self.hat_can = f"moc_ot_t{self.ot_i + 1}_{self.ot_j + 1}"      # CHI KHI PHAT TRIEN: luu vi tri hat ao de do cua tay
                                self.ot_j += 1
                                self.ot_tb = t
                                self.ot_C = g1_.copy() if lo_ != "di" else self.ot_C
                                if self.ot_j >= len(self.ot_ds):
                                    self.ot_i += 1
                                    self.ot_ds = None
                    elif self.xt_pha == "B5_DO":                       # cho runner do lo co lan dau
                        if getattr(self, "co_do", None) is not None or k > 3.0:
                            self.b5_tp = t
                            self.xt_pha, self.xt_t0 = "B5_DI", t
                    elif self.xt_pha == "B5_DI" and B5_CO and not B5_DEMO and not B5_QD and not B5_CK:             # R0 dua LO CO ve dau, nang dan; chi ha khi lo co tren dau
                        d_ = min(float(np.hypot(*(BP[0, :2] - np.array(pp_, dtype=float)))) for pp_ in B2_NGUOI.values())
                        dt5_ = max(0.0, t - getattr(self, "b5_tp", t))
                        self.b5_tp = t
                        cd_ = getattr(self, "co_do", None)
                        if cd_ is not None and cd_.get("ten") != getattr(self, "b5_co_ten", ""):
                            self.b5_co_ten = cd_["ten"]
                            v_ = np.array(cd_["ve_dau"], dtype=float)
                            if np.hypot(*v_) > 1e-3:
                                self.b5_u = v_ / float(np.hypot(*v_))
                            print(f"[B5] t={t:.1f} lo co ({cd_['ten']}): lech ngang {100 * cd_['ngang']:.0f} cm, cao {100 * cd_['cao']:+.0f} cm so dinh dau "
                                  f"-> huong R0 ({self.b5_u[0]:+.2f},{self.b5_u[1]:+.2f}) | lift0 {lift[0]:.3f}", flush=True)
                        if getattr(self, "b5_u", None) is None:
                            v_ = np.array(B2_NGUOI["co"], dtype=float) - np.asarray(g[0][:2], dtype=float)
                            self.b5_u = v_ / max(float(np.hypot(*v_)), 1e-6)
                        cho5_ = GIU_ARM and ARM_LECH > 0 and abs(self.b5_arm[0] - arm[0]) > (0.6 if getattr(self, "b5_cho", False) else 0.75) * ARM_LECH
                        if cho5_ and not getattr(self, "b5_cho", False):
                            self.b5_cho_t0 = t
                        self.b5_cho = cho5_
                        ly_ = None
                        if cd_ is not None and cd_.get("tren"):
                            ly_ = "LO CO TREN DAU"
                        elif getattr(self, "co_dung", None):
                            ly_ = self.co_dung
                        elif d_ < B2_DMIN:
                            ly_ = f"GAN NGUOI {d_:.3f}"
                        elif cho5_ and t - getattr(self, "b5_cho_t0", t) > ARM_CHO_MAX:
                            ly_ = "ARM KHONG VE DUOC"
                        elif self.b5_s >= self.b5_tien:
                            ly_ = f"HET QUANG DI {self.b5_tien:.2f} m"
                        if ly_ is None and not cho5_:
                            st_ = min(B5_V * dt5_, self.b5_tien - self.b5_s)
                            self.b5_s += st_
                            self.b5_pos = self.b5_pos + st_ * self.b5_u
                            self.giu_P[0] = self.b5_pos.copy()
                        lt[0] = min(B5_LIFT, self.b5_l0[0] + B5_NANG_DOC * self.b5_s)
                        mv_ = float(np.hypot(*(BP[0, :2] - self.b5_P0[0])))
                        if self.b5_s >= (self.b5_moc + 1) * B4_BUOC - 0.003:
                            self.b5_moc += 1
                            cm_ = int(round(100 * self.b5_moc * B4_BUOC))
                            print(f"[B5] t={t:.1f} moc_b5_{cm_:02d}: R0 di {100 * self.b5_s:.1f} cm (de cach dau {100 * mv_:.1f}) | lift0 {lift[0]:.3f} "
                                  f"kep0 z {zc[0]:.3f} | gan nguoi {d_:.3f} | arm0 {arm[0]:.3f} lech {100 * abs(self.b5_arm[0] - arm[0]):.1f} cm", flush=True)
                            self.events.append(f"B5_{cm_:02d}")
                            mb_ = int(round(100 * B4_MOC_BUOC))
                            if mb_ > 0 and cm_ % mb_ != 0:
                                if LUU_MOC:
                                    self.hat_can = f"moc_b5_{cm_:02d}"
                            else:
                                self.luu_moc(f"moc_b5_{cm_:02d}")
                        if ly_ is not None:
                            self.giu_P[0] = BP[0, :2].copy()
                            self.b5_l0[0] = float(lift[0])
                            self.b5_da_ha = ly_ == "LO CO TREN DAU"
                            print(f"[B5] t={t:.1f} R0 DI xong (DUNG: {ly_}): di {100 * self.b5_s:.1f} cm | lift0 {lift[0]:.3f} kep0 z {zc[0]:.3f} | "
                                  f"de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) -> {'HA NHANH' if self.b5_da_ha else 'GIU, KHONG HA'}", flush=True)
                            self.events.append("B5_DI_XONG")
                            if self.b5_da_ha:
                                self.events.append("B5_BAT_DAU_HA")
                                self.xt_pha, self.xt_t0 = "B5_HA", t
                            else:
                                if B5_MOC:
                                    self.luu_moc(B5_MOC + "_khong_ha")
                                self.xt_pha, self.xt_t0 = "B5_DUNG", t
                    elif self.xt_pha == "B5_DI" and not B5_DEMO and not B5_QD and not B5_CK:       # R0 tien doc nguoi + nang dan
                        d_ = min(float(np.hypot(*(BP[0, :2] - np.array(pp_, dtype=float)))) for pp_ in B2_NGUOI.values())
                        gan_ = d_ < B2_DMIN
                        dt5_ = max(0.0, t - getattr(self, "b5_tp", t))
                        self.b5_tp = t
                        cho5_ = GIU_ARM and ARM_LECH > 0 and abs(self.b5_arm[0] - arm[0]) > (0.6 if getattr(self, "b5_cho", False) else 0.75) * ARM_LECH
                        if cho5_ and not getattr(self, "b5_cho", False):
                            self.b5_cho_t0 = t
                        self.b5_cho = cho5_
                        armdung_ = bool(cho5_ and t - getattr(self, "b5_cho_t0", t) > ARM_CHO_MAX)   # arm khong ve duoc -> ket thuc di
                        if cho5_:
                            self.b5_cho_t = getattr(self, "b5_cho_t", 0.0) + dt5_
                        if not gan_ and not armdung_:
                            if ARM_LECH > 0 and GIU_ARM:
                                if not cho5_:
                                    self.b5_s = min(self.b5_tien, self.b5_s + B5_V * dt5_)
                            else:
                                self.b5_s = min(self.b5_tien, k * B5_V)
                            self.giu_P[0] = self.b5_P0[0] + self.b5_s * (self.b5_u if getattr(self, "b5_u", None) is not None else -fw_)
                        lt[0] = self.b5_l0[0] + (B5_LIFT - self.b5_l0[0]) * self.b5_s / max(self.b5_tien, 1e-6)
                        if B5_R1_LIFT2 > 0 and B5_DAY and abs(self.b5_l0[1] - B5_R1_LIFT2) > 1e-6:
                            self.b5_l0[1] = B5_R1_LIFT2
                            lt[1] = B5_R1_LIFT2
                            print(f"[B5] t={t:.1f} R1 nang lift -> {B5_R1_LIFT2} (giu than truoc ao tren cao)", flush=True)
                        cd5_ = getattr(self, "co_do", None) if B5_CHO_CO else None
                        tren5_ = bool(cd5_ is not None and cd5_.get("tren"))
                        dung5_ = getattr(self, "co_dung", None) if B5_CHO_CO else None
                        mv_ = float(np.hypot(*(BP[0, :2] - self.b5_P0[0])))
                        if mv_ >= (self.b5_moc + 1) * B4_BUOC - 0.003:
                            self.b5_moc += 1
                            cm_ = int(round(100 * self.b5_moc * B4_BUOC))
                            print(f"[B5] t={t:.1f} moc_b5_{cm_:02d}: R0 di {100 * mv_:.1f} cm | lift0 {lift[0]:.3f} kep0 z {zc[0]:.3f} | gan nguoi {d_:.3f} | arm0 {arm[0]:.3f} lech {100 * abs(self.b5_arm[0] - arm[0]):.1f} cm", flush=True)
                            self.events.append(f"B5_{cm_:02d}")
                            mb_ = int(round(100 * B4_MOC_BUOC))
                            if mb_ > 0 and cm_ % mb_ != 0:
                                if LUU_MOC:
                                    self.hat_can = f"moc_b5_{cm_:02d}"
                            else:
                                self.luu_moc(f"moc_b5_{cm_:02d}")
                        if gan_ or armdung_ or tren5_ or dung5_ or (self.b5_s >= self.b5_tien and np.hypot(*(self.giu_P[0] - BP[0, :2])) < 0.015 and abs(lt[0] - lift[0]) < LIFT_TOL) \
                                or k > self.b5_tien / max(B5_V, 1e-3) + 8.0 + getattr(self, "b5_cho_t", 0.0):
                            if gan_ or armdung_:
                                self.giu_P[0] = BP[0, :2].copy()
                            self.b5_l0[0] = float(lt[0])
                            ly5_ = (f" (DUNG: GAN NGUOI {d_:.3f} m)" if gan_ else "") + \
                                (f" (DUNG: ARM LECH {100 * abs(self.b5_arm[0] - arm[0]):.1f} cm, khong ve duoc sau {ARM_CHO_MAX:.0f} s)" if armdung_ else "")
                            print(f"[B5] t={t:.1f} R0 DI xong{ly5_}: di {100 * mv_:.1f} cm | "
                                  f"lift0 {lift[0]:.3f} kep0 z {zc[0]:.3f} | de0 ({BP[0,0]:.2f},{BP[0,1]:.2f})", flush=True)
                            self.events.append("B5_DI_XONG")
                            if B5_VONG:                                 # dua kep R0 ra SAU LUNG roi moi ha
                                self.giu_P[0] = BP[0, :2].copy()
                                self.b5_vong_d0 = self.cach_dau(g[0], zc[0])
                                self.b5_vong_l1 = float(self.b5_l0[1])
                                print(f"[VONG] t={t:.1f} R0 di xong -> luu {B5_VONG_MOC or '(khong luu)'} | {self.mo_ta_kep(g[0], zc[0], fw_, ng_)}", flush=True)
                                if B5_VONG_MOC:
                                    self.luu_moc(B5_VONG_MOC)
                                self.xt_pha, self.xt_t0 = "B5_VONG_R1", t
                            elif (tren5_ or not B5_CHO_CO) and B5_SAT:     # dua kep R0 toi canh dau (demo7) roi moi ha
                                dh_ = np.asarray(g[0][:2], dtype=float) - np.array(B5_DAU, dtype=float)
                                ben_ = 1.0 if float(dh_ @ ng_) >= 0 else -1.0                 # R0 dang o ben trai (+) / phai (-) nguoi
                                if B5_SAT_BEN != 0:
                                    ben_ = float(np.sign(B5_SAT_BEN))
                                Tg_ = np.array(B5_DAU, dtype=float) + B5_SAT_REL[0] * fw_ + ben_ * abs(B5_SAT_REL[1]) * ng_
                                self.b5_sat_ben = ben_
                                self.b5_sat_f0 = float(dh_ @ fw_)                                # giu "truoc" luc di ngang
                                self.b5_sat_T = Tg_
                                ln_ = float(lift[0] + (B5_DAU_Z + B5_DAU_CAO + B5_SAT_TREN - zc[0]))
                                self.b5_sat_lift = min(ln_, B5_SAT_LIFT_MAX)
                                self.b5_sat_lp, self.b5_sat_lt0 = float(lift[0]), t
                                print(f"[B5] t={t:.1f} SAT DAU (duong vong): kep0 ({g[0][0]:.3f},{g[0][1]:.3f}) z {zc[0]:.3f} truoc {float(dh_ @ fw_):+.3f} trai {float(dh_ @ ng_):+.3f} "
                                      f"| cach dau {self.cach_dau(g[0], zc[0]):.3f} | 1) NANG lift -> {self.b5_sat_lift:.3f} (can {ln_:.3f} de kep cao hon dinh dau {100 * B5_SAT_TREN:.0f} cm) "
                                      f"2) NGANG toi trai {ben_ * abs(B5_SAT_REL[1]):+.3f} 3) LUI toi truoc {B5_SAT_REL[0]:+.3f} 4) lift ve {B5_LIFT} 5) HA NHANH", flush=True)
                                self.xt_pha, self.xt_t0 = "B5_SAT_NANG", t
                            elif tren5_ or not B5_CHO_CO:
                                if B5_CHO_CO:
                                    self.giu_P[0] = BP[0, :2].copy()
                                    print(f"[B5] t={t:.1f} LO CO TREN DAU ({cd5_['ten']}) -> HA NHANH", flush=True)
                                self.events.append("B5_BAT_DAU_HA")
                                self.xt_pha, self.xt_t0 = "B5_HA", t
                            elif dung5_:
                                self.giu_P[0] = BP[0, :2].copy()
                                print(f"[B5] t={t:.1f} KHONG HA: {dung5_}", flush=True)
                                if B5_MOC:
                                    self.luu_moc(B5_MOC + "_khong_ha")
                                self.xt_pha, self.xt_t0 = "B5_DUNG", t
                            else:
                                print(f"[B5] t={t:.1f} lo co CHUA tren dau -> dung giu, do lo co moi 1 s (toi {B5_CHO_CO_T:.0f} s)", flush=True)
                                self.b5_cho_n = 0
                                self.xt_pha, self.xt_t0 = "B5_CHO_CO", t
                    elif self.xt_pha == "B5_CHO_CO":                   # R0 dung giu o lift cao, cho lo co len tren dau
                        cd5_ = getattr(self, "co_do", None)
                        if k >= self.b5_cho_n + 1.0 and LUU_MOC:
                            self.b5_cho_n += 1
                            self.hat_can = f"moc_b5_cho{self.b5_cho_n:02d}"
                        if cd5_ is not None and cd5_.get("tren"):
                            print(f"[B5] t={t:.1f} LO CO TREN DAU ({cd5_['ten']}) sau cho {k:.1f} s -> HA NHANH", flush=True)
                            self.events.append("B5_BAT_DAU_HA")
                            self.xt_pha, self.xt_t0 = "B5_HA", t
                        elif getattr(self, "co_dung", None) or k > B5_CHO_CO_T:
                            ly_ = getattr(self, "co_dung", None) or f"HET {B5_CHO_CO_T:.0f} s CHO"
                            print(f"[B5] t={t:.1f} KHONG HA ({ly_}): lift0 {lift[0]:.3f} kep0 z {zc[0]:.3f}", flush=True)
                            self.events.append("B5_KHONG_HA")
                            if B5_MOC:
                                self.luu_moc(B5_MOC + "_khong_ha")
                            self.xt_pha, self.xt_t0 = "B5_DUNG", t
                    elif B5_CK and (self.xt_pha == "B5_DI" or self.xt_pha.startswith("B5_CK_")):   # R1 kep co ao mang qua dau (12/11)
                        H_ = np.array(B5_DAU, dtype=float)
                        dinh_ = B5_DAU_Z + B5_DAU_CAO
                        e1_ = np.array([np.cos(yaw[1]), np.sin(yaw[1])])
                        p1_ = np.array([-np.sin(yaw[1]), np.cos(yaw[1])])
                        g1_ = np.array([float(g[1][0]), float(g[1][1]), float(zc[1])])
                        cd_ = getattr(self, "co_do", None)
                        rd_ = getattr(self, "r_dinh", None) or [False, False]
                        lt[0] = self.b5_l0[0]
                        def _vanh_gan(cd, dz=0.0):
                            V_ = np.asarray(cd["vanh"], dtype=float)
                            P_ = V_[int(np.argmin(np.linalg.norm(V_ - g1_, axis=1)))].copy()
                            P_[2] -= dz
                            return P_
                        def _co_txt(cd):
                            return "lo co ?" if cd is None else (f"lo co {cd['ten']}: lech ngang {100 * cd['ngang']:.0f} cm (truoc {100 * cd['truoc']:+.0f}, trai {100 * cd['trai']:+.0f}), "
                                                                f"{'CAO' if cd['cao'] >= 0 else 'THAP'} hon dinh dau {100 * abs(cd['cao']):.0f} cm{' TREN DAU' if cd.get('tren') else ''}")
                        if self.xt_pha == "B5_DI":
                            self.co_do, self.b5_ck_n, self.b5_ck_thu, self.b5_ck_ten = None, 0, 0, ""
                            self.giu_P[0] = BP[0, :2].copy()
                            if LUU_MOC:
                                self.hat_can = "moc_b5_ck00"
                            print(f"[CK] t={t:.1f} BAT DAU R1 kep co ao: kep1 ({g1_[0]:.3f},{g1_[1]:.3f},{g1_[2]:.3f}) arm1 {arm[1]:.3f} lift1 {lift[1]:.3f} "
                                  f"kep1 mo {float(JP[1, 11]):.3f} | R0 giu gau lift0 {lift[0]:.3f}", flush=True)
                            self.xt_pha, self.xt_t0, k = "B5_CK_DO", t, 0.0
                        if self.xt_pha not in ("B5_CK_DO",) and k >= 0.25 * (self.b5_ck_n + 1) and LUU_MOC:
                            self.b5_ck_n += 1
                            self.hat_can = f"moc_b5_ck{self.b5_ck_n:02d}"
                        if int(t * 10) % 5 == 0 and self.xt_pha != "B5_CK_DO":
                            print(f"[CK] t={t:.1f} {self.xt_pha} k={k:.1f}: kep1 ({g1_[0]:.3f},{g1_[1]:.3f},{g1_[2]:.3f}) arm1 {arm[1]:.3f} lift1 {lift[1]:.3f} "
                                  f"dinh R1 {rd_[1]} | {_co_txt(cd_)} | lift0 {lift[0]:.3f}", flush=True)
                        if self.xt_pha == "B5_CK_DO":
                            if cd_ is not None and "vanh" in cd_:
                                self.b5_ck_P, self.b5_ck_ten = _vanh_gan(cd_, 0.0), cd_["ten"]
                                print(f"[CK] t={t:.1f} A) {_co_txt(cd_)} -> R1 toi diem vanh gan nhat ({self.b5_ck_P[0]:.3f},{self.b5_ck_P[1]:.3f},{self.b5_ck_P[2]:.3f}) "
                                      f"cach kep1 {100 * float(np.linalg.norm(self.b5_ck_P - g1_)):.1f} cm (lan thu {self.b5_ck_thu + 1})", flush=True)
                                self.xt_pha, self.xt_t0 = "B5_CK_TOI", t
                            elif k > 4.0:
                                print(f"[CK] t={t:.1f} LOI: khong co so do lo co tu runner -> DUNG", flush=True)
                                self.xt_pha, self.xt_t0 = "B5_DUNG", t
                        elif self.xt_pha == "B5_CK_TOI":
                            if cd_ is not None and "vanh" in cd_ and cd_.get("ten") != self.b5_ck_ten:
                                self.b5_ck_ten = cd_["ten"]
                                self.b5_ck_P = _vanh_gan(cd_, 0.02 * self.b5_ck_thu)
                            d_ = self.b5_ck_P - g1_
                            al_, la_ = float(d_[:2] @ e1_), float(d_[:2] @ p1_)
                            self.b5_arm[1] = float(np.clip(arm[1] + al_, 0.0, 0.50))
                            self.giu_P[1] = BP[1, :2] + la_ * p1_
                            self.b5_l0[1] = float(lift[1] + d_[2])
                            lt[1] = self.b5_l0[1]
                            if float(np.linalg.norm(d_)) < 0.02 or k > 10.0:
                                print(f"[CK] t={t:.1f} A) R1 toi diem vanh{' (HET GIO)' if k > 10.0 else ''}: con {100 * float(np.linalg.norm(d_)):.1f} cm -> DONG KEP", flush=True)
                                self.giu_P[1] = BP[1, :2].copy()
                                self.b5_l0[1] = float(lift[1])
                                self.b5_arm[1] = float(arm[1])
                                self.xt_pha, self.xt_t0 = "B5_CK_KEP", t
                        elif self.xt_pha == "B5_CK_KEP":
                            if k < 0.2:
                                a[1, 8] = 1.0
                            if rd_[1] and k > 1.2:
                                print(f"[CK] t={t:.1f} A) R1 DA DINH AO sau {k:.1f} s | {_co_txt(cd_)} -> B) NANG", flush=True)
                                self.events.append("B5_CK_KEP_XONG")
                                self.b5_ck_l1 = float(lift[1])
                                self.xt_pha, self.xt_t0 = "B5_CK_NANG", t
                            elif k > 3.5:
                                self.b5_ck_thu += 1
                                print(f"[CK] t={t:.1f} A) R1 KHONG DINH AO (lan {self.b5_ck_thu}/{B5_CK_THU}) kep1 {float(JP[1, 11]):.3f}", flush=True)
                                if self.b5_ck_thu >= B5_CK_THU:
                                    self.events.append("B5_CK_KHONG_DINH")
                                    self.xt_pha, self.xt_t0 = "B5_DUNG", t
                                else:
                                    self.xt_pha, self.xt_t0 = "B5_CK_MO", t
                        elif self.xt_pha == "B5_CK_MO":                 # mo kep, do lai, thu thap hon 2 cm
                            if k < 0.2:
                                a[1, 8] = -1.0
                            if k > 1.2:
                                self.co_do = None
                                if LUU_MOC:
                                    self.hat_can = f"moc_b5_ckmo{self.b5_ck_thu}"
                                self.xt_pha, self.xt_t0 = "B5_CK_DO", t
                        elif self.xt_pha == "B5_CK_NANG":
                            self.b5_l0[1] = min(B5_CK_LIFT, self.b5_ck_l1 + 0.06 * k)
                            lt[1] = self.b5_l0[1]
                            r0ok_ = True
                            if B5_CK_R0:
                                self.b5_l0[0] = B5_QD_LIFT
                                lt[0] = B5_QD_LIFT
                                if k < 0.06:
                                    self.b5_ck_lp0, self.b5_ck_tp0 = float(lift[0]), t
                                if t - self.b5_ck_tp0 >= 0.5:
                                    self.b5_ck_r0dung = lift[0] - self.b5_ck_lp0 < 0.003
                                    self.b5_ck_lp0, self.b5_ck_tp0 = float(lift[0]), t
                                r0ok_ = bool(getattr(self, "b5_ck_r0dung", False)) or (zc[0] - (B5_DAU_Z + B5_DAU_CAO) >= B5_QD_TREN + 0.04)
                            if ((self.b5_l0[1] >= B5_CK_LIFT - 1e-6 and abs(lift[1] - B5_CK_LIFT) < LIFT_TOL) and r0ok_) or k > 8.0:
                                print(f"[CK] t={t:.1f} B) NANG xong: lift1 {lift[1]:.3f} kep1 z {g1_[2]:.3f} dinh {rd_[1]} | lift0 {lift[0]:.3f} kep0 z {zc[0]:.3f} "
                                      f"(cao hon dinh dau {100 * (zc[0] - B5_DAU_Z - B5_DAU_CAO):+.1f} cm) | {_co_txt(cd_)} -> QUA DAU", flush=True)
                                self.b5_ck_g0s = np.asarray(g[0][:2], dtype=float).copy()
                                self.events.append("B5_CK_NANG_XONG")
                                self.xt_pha, self.xt_t0 = "B5_CK_QUA", t
                        elif self.xt_pha == "B5_CK_QUA":
                            T_ = H_ + B5_CK_SAU * fw_
                            d_ = T_ - g1_[:2]
                            al_, la_ = float(d_ @ e1_), float(d_ @ p1_)
                            a_dich = float(np.clip(arm[1] + al_, 0.0, 0.50))
                            con_ = al_ - (a_dich - arm[1])                  # phan arm khong du -> de R1 tien
                            dm1_ = min(float(np.hypot(*(BP[1, :2] - np.array(pp_, dtype=float)))) for pp_ in B2_NGUOI.values())
                            if dm1_ < 0.25:
                                con_ = min(con_, 0.0)
                            self.b5_arm[1] = a_dich
                            self.giu_P[1] = BP[1, :2] + max(con_, 0.0) * e1_ + la_ * p1_
                            tren_ = bool(cd_ is not None and cd_.get("tren"))
                            r0xong_ = True
                            if B5_CK_R0:                                     # R0 di qua dinh dau cung luc (de manh)
                                T0_ = H_ + B5_QD_SAU[0] * fw_ + B5_QD_SAU[1] * ng_
                                s0_ = min(1.0, k / max(B5_CK_T, 1e-3))
                                T0t_ = self.b5_ck_g0s + s0_ * (T0_ - self.b5_ck_g0s)
                                dh0_ = np.asarray(g[0][:2], dtype=float) - H_
                                f0_, l0_ = float(dh0_ @ fw_), float(dh0_ @ ng_)
                                tren0_ = zc[0] - (B5_DAU_Z + B5_DAU_CAO)
                                if float(np.hypot(f0_, l0_)) < 0.15 and tren0_ < B5_QD_TREN:
                                    v0_ = np.zeros(2)
                                else:
                                    ff0_ = (T0_ - self.b5_ck_g0s) / max(B5_CK_T, 1e-3) if s0_ < 1.0 else np.zeros(2)
                                    v0_ = ff0_ + 3.0 * (T0t_ - np.asarray(g[0][:2], dtype=float))
                                drive(a, 0, float(v0_[0]), float(v0_[1]), yaw[0], B5_QD_VMAX)
                                self.giu_P[0] = BP[0, :2].copy()
                                r0xong_ = f0_ <= -B5_QD_SAU_MIN
                                if int(t * 10) % 5 == 0:
                                    print(f"[CK] t={t:.1f} R0 QUA: {self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | kep0 cao hon dinh dau {100 * tren0_:+.1f} cm", flush=True)
                            if tren_ or (float(np.hypot(*d_)) < 0.03 and r0xong_) or k > (B5_CK_QUA_T if B5_CK_R0 else 12.0):
                                print(f"[CK] t={t:.1f} B) QUA DAU xong sau {k:.1f} s ({'LO CO TREN DAU' if tren_ else ('kep toi dich' if float(np.hypot(*d_)) < 0.03 else 'HET GIO')}): "
                                      f"kep1 ({g1_[0]:.3f},{g1_[1]:.3f},{g1_[2]:.3f}) dinh {rd_[1]} | {_co_txt(cd_)} -> C) HA (R1 ha {B5_CK_HA} + mo kep, R0 ha nhanh)", flush=True)
                                self.giu_P[1] = BP[1, :2].copy()
                                self.giu_P[0] = BP[0, :2].copy()
                                self.b5_ck_l2 = float(lift[1])
                                self.events.append("B5_BAT_DAU_HA")
                                self.xt_pha, self.xt_t0 = "B5_CK_HA", t
                        elif self.xt_pha == "B5_CK_HA":
                            lt[0] = B5_HA_Z
                            a[0, 3] = -1.0
                            self.b5_l0[1] = self.b5_ck_l2 - B5_CK_HA
                            lt[1] = self.b5_l0[1]
                            if 0.8 <= k < 1.0:
                                a[1, 8] = -1.0
                            if k > 4.0:
                                print(f"[CK] t={t:.1f} C) HA xong: lift0 {lift[0]:.3f} lift1 {lift[1]:.3f} | {_co_txt(cd_)}", flush=True)
                                self.events.append("B5_HA_XONG")
                                self.b5_l0[0] = B5_HA_Z
                                self.xt_pha, self.xt_t0 = "B5_GIU", t
                    elif B5_QD and (self.xt_pha == "B5_DI" or self.xt_pha.startswith("B5_QD_")):   # qua dinh dau (12/11)
                        cd_ = self.cach_dau(g[0], zc[0])
                        dh_ = np.asarray(g[0][:2], dtype=float) - np.array(B5_DAU, dtype=float)
                        f_, l_ = float(dh_ @ fw_), float(dh_ @ ng_)
                        dinh_ = B5_DAU_Z + B5_DAU_CAO
                        tren_ = zc[0] - dinh_                                   # kep cao hon dinh dau bao nhieu
                        H_ = np.array(B5_DAU, dtype=float)
                        if self.xt_pha == "B5_DI":
                            self.b5_qd_d0, self.b5_qd_n, self.b5_qd_p0 = cd_, 0, float(self.w_mang[0][1])
                            self.b5_qd_dau, self.b5_qd_lp, self.b5_qd_tp, self.b5_qd_zp = 1.0, float(lift[0]), t, float(zc[0])
                            print(f"[QD] t={t:.1f} BAT DAU (qua dinh dau): {self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | kep cao hon dinh dau {100 * tren_:+.1f} cm "
                                  f"| lift0 {lift[0]:.3f} pitch0 {self.b5_qd_p0:+.3f}", flush=True)
                            self.xt_pha, self.xt_t0, k = "B5_QD_NANG", t, 0.0
                        if LUU_MOC and t - getattr(self, "b5_qd_tm", -1e9) >= 0.25:   # do lo co + cua tay ao (runner) moi 0.25 s
                            self.b5_qd_tm = t
                            self.b5_qd_n += 1
                            self.hat_can = f"moc_b5_qd{self.b5_qd_n:02d}"
                        if int(t * 10) % 5 == 0:
                            print(f"[QD] t={t:.1f} {self.xt_pha}: {self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | kep cao hon dinh dau {100 * tren_:+.1f} cm "
                                  f"| lift0 {lift[0]:.3f} pitch0 {float(JP[0, 9]):+.3f}", flush=True)
                        lt[0] = B5_QD_LIFT
                        # ngoc co tay khi lift khong tang them ma kep chua du cao
                        if t - self.b5_qd_tp >= 0.5:
                            ket_ = lift[0] - self.b5_qd_lp < 0.003
                            if ket_ and tren_ < B5_QD_TREN and abs(float(self.w_mang[0][1]) - self.b5_qd_p0) < B5_QD_PITCH_MAX:
                                if zc[0] < self.b5_qd_zp - 0.002 and abs(float(self.w_mang[0][1]) - self.b5_qd_p0) > 0.01:
                                    self.b5_qd_dau = -self.b5_qd_dau            # ngoc sai chieu (kep thap di) -> doi chieu
                                    print(f"[QD] t={t:.1f} pitch sai chieu (kep z {self.b5_qd_zp:.3f} -> {zc[0]:.3f}) -> doi chieu", flush=True)
                                self.w_mang[0][1] = float(self.w_mang[0][1]) + 0.05 * self.b5_qd_dau
                            self.b5_qd_lp, self.b5_qd_tp, self.b5_qd_zp = float(lift[0]), t, float(zc[0])
                        if cd_ < B5_SAT_DMIN and cd_ < self.b5_qd_d0 - 0.002:
                            print(f"[QD] t={t:.1f} CANH BAO {self.xt_pha}: kep0 cach dau {cd_:.3f} < {B5_SAT_DMIN} va gan hon luc bat dau ({self.b5_qd_d0:.3f}) "
                                  f"-> DUNG, KHONG HA | {self.mo_ta_kep(g[0], zc[0], fw_, ng_)}", flush=True)
                            self.giu_P[0] = BP[0, :2].copy()
                            self.b5_l0[0] = float(lift[0])
                            self.events.append("B5_QD_DUNG")
                            print(f"[TREO] t={t:.1f} QD qua gan dau -> VAN HA NHANH (truoc day dung yen mai)", flush=True)
                            self.events.append("B5_BAT_DAU_HA")
                            self.b5_ha_n = 0
                            self.xt_pha, self.xt_t0 = "B5_HA", t
                        elif self.xt_pha == "B5_QD_KET" and B5_QD_KET_HA is not None and f_ <= B5_QD_KET_HA:
                            # 15/11: ket nhung kep DA QUA dinh dau (truoc <= b5_qd_ket_ha) -> van HA (seed 42 ha o truoc -0.062 -> 50/50)
                            print(f"[QD] t={t:.1f} KET NHUNG KEP DA QUA DINH DAU (truoc {f_:+.3f} <= {B5_QD_KET_HA:+.3f}) -> VAN HA NHANH", flush=True)
                            drive(a, 0, 0.0, 0.0, yaw[0], B5_QD_VMAX)
                            self.giu_P[0] = BP[0, :2].copy()
                            self.b5_l0[0] = float(lift[0])
                            self.events.append("B5_BAT_DAU_HA")
                            if B5_QD_MOC_HA and LUU_MOC:
                                self.luu_moc(B5_QD_MOC_HA)
                            self.b5_ha_n = 0
                            self.xt_pha, self.xt_t0 = "B5_HA", t
                        elif self.xt_pha == "B5_QD_KET":                     # 19/11 chong treo: truoc day dung yen mai -> VAN HA NHANH
                            print(f"[TREO] t={t:.1f} QD KET (truoc {f_:+.3f}) -> VAN HA NHANH (truoc day dung yen mai)", flush=True)
                            drive(a, 0, 0.0, 0.0, yaw[0], B5_QD_VMAX)
                            self.giu_P[0] = BP[0, :2].copy()
                            self.b5_l0[0] = float(lift[0])
                            self.events.append("B5_BAT_DAU_HA")
                            self.b5_ha_n = 0
                            self.xt_pha, self.xt_t0 = "B5_HA", t
                        elif self.xt_pha == "B5_QD_NANG":
                            self.giu_P[0] = BP[0, :2].copy() if k < 0.06 else self.giu_P[0]
                            if tren_ >= B5_QD_TREN or k > 8.0:
                                print(f"[QD] t={t:.1f} 1) NANG xong sau {k:.1f} s{' (HET GIO)' if tren_ < B5_QD_TREN else ''}: kep cao hon dinh dau {100 * tren_:+.1f} cm "
                                      f"| lift0 {lift[0]:.3f} pitch0 {float(JP[0, 9]):+.3f} (dat {float(self.w_mang[0][1]):+.3f})", flush=True)
                                self.events.append("B5_QD_NANG_XONG")
                                self.xt_pha, self.xt_t0 = "B5_QD_TRUOC", t
                        elif self.xt_pha in ("B5_QD_TRUOC", "B5_QD_QUA"):
                            dich_ = B5_QD_TRUOC if self.xt_pha == "B5_QD_TRUOC" else B5_QD_SAU
                            Tg_ = H_ + dich_[0] * fw_ + dich_[1] * ng_
                            if k < 0.06 or getattr(self, "b5_qd_g1", None) is None:
                                self.b5_qd_g1 = np.asarray(g[0][:2], dtype=float).copy()      # diem bat dau buoc (dich chay tu day)
                                self.b5_qd_s, self.b5_qd_tp2 = 0.0, t
                                if self.xt_pha == "B5_QD_QUA" and B5_QD_R1_ARM >= 0:
                                    self.b5_arm[1] = B5_QD_R1_ARM
                                    print(f"[QD] t={t:.1f} R1 RUT arm {arm[1]:.3f} -> {B5_QD_R1_ARM:.2f}", flush=True)
                            if self.xt_pha == "B5_QD_QUA" and B5_QD_R1_ARM >= 0 and arm[1] > B5_QD_R1_ARM + 0.01:
                                a[1, 4] = -1.0
                            e_ = Tg_ - np.asarray(g[0][:2], dtype=float)
                            ne_ = float(np.hypot(*e_))
                            gan_ = float(np.hypot(f_, l_)) < 0.15
                            cho_ = gan_ and tren_ < B5_QD_TREN                  # gan dau ma chua du cao -> DUNG di
                            dtq_ = max(0.0, t - self.b5_qd_tp2)
                            self.b5_qd_tp2 = t
                            if not cho_:
                                self.b5_qd_s = min(1.0, self.b5_qd_s + dtq_ / max(B5_QD_T, 1e-3))
                            Tt_ = self.b5_qd_g1 + self.b5_qd_s * (Tg_ - self.b5_qd_g1)        # dich chay theo thoi gian
                            et_ = Tt_ - np.asarray(g[0][:2], dtype=float)
                            if cho_:
                                v_ = np.zeros(2)
                            else:
                                ff_ = (Tg_ - self.b5_qd_g1) / max(B5_QD_T, 1e-3) if self.b5_qd_s < 1.0 else np.zeros(2)
                                em_ = self.xt_pha == "B5_QD_QUA" and B5_QD_QUA_VMAX is not None
                                v_ = ff_ + (B5_QD_QUA_K if em_ else 3.0) * et_
                            vm_ = B5_QD_QUA_VMAX if (self.xt_pha == "B5_QD_QUA" and B5_QD_QUA_VMAX is not None) else B5_QD_VMAX
                            drive(a, 0, float(v_[0]), float(v_[1]), yaw[0], vm_)
                            self.giu_P[0] = BP[0, :2].copy()
                            het_ = (self.xt_pha == "B5_QD_TRUOC" and k > 8.0) or (self.xt_pha == "B5_QD_QUA" and k > B5_QD_HA_T)
                            som_ = self.xt_pha == "B5_QD_QUA" and k < B5_QD_QUA_MIN_T   # chua du thoi gian toi thieu -> chua cho xong
                            sau_ = self.xt_pha == "B5_QD_QUA" and f_ <= -B5_QD_SAU_MIN and not cho_ and not som_
                            if self.xt_pha == "B5_QD_QUA" and B5_QD_KET_T > 0:
                                if k < 0.06 or getattr(self, "b5_qd_kf", None) is None or f_ < self.b5_qd_kf - 0.01:
                                    self.b5_qd_kf, self.b5_qd_kt = f_, t                 # moc tien gan nhat (truoc dau)
                                elif t - self.b5_qd_kt > B5_QD_KET_T and f_ > -B5_QD_SAU_MIN:
                                    print(f"[QD] t={t:.1f} KHONG QUA DUOC DAU: {B5_QD_KET_T:.0f} s kep khong tien them 1 cm (truoc {f_:+.3f}, "
                                          f"cao hon dinh dau {100 * tren_:+.1f} cm) | de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) | R1 arm {arm[1]:.3f} -> DUNG, KHONG HA", flush=True)
                                    self.events.append("B5_QD_KHONG_QUA")
                                    self.giu_P[0] = BP[0, :2].copy()
                                    self.b5_qd_g1 = None
                                    if LUU_MOC:
                                        self.luu_moc("moc_qd_ket")
                                    self.xt_pha, self.xt_t0 = "B5_QD_KET", t
                            cua_ok_ = True
                            if self.xt_pha == "B5_QD_QUA" and B5_QD_CHO_CUA:    # CHI KHI PHAT TRIEN: runner do 2 tay qua cua tay ao (policy.cua_ra)
                                cua_ok_ = bool(getattr(self, "cua_ra", False)) or k > B5_QD_HA_T + B5_QD_CUA_MAX
                                if ((ne_ < 0.02 and self.b5_qd_s >= 1.0) or sau_ or het_) and int(t * 10) % 5 == 0:
                                    print(f"[QD] t={t:.1f} " + ("CA 2 BAN TAY DA RA -> duoc ha" if getattr(self, "cua_ra", False) else
                                          ("HET GIO CHO CUA -> van ha" if cua_ok_ else "CHO 2 tay ra khoi cua tay ao")), flush=True)
                            if ((ne_ < 0.02 and self.b5_qd_s >= 1.0 and not som_) or sau_ or het_) and cua_ok_:
                                print(f"[QD] t={t:.1f} {'2) TRUOC' if self.xt_pha == 'B5_QD_TRUOC' else '3) QUA DAU'} xong sau {k:.1f} s{' (HET GIO)' if het_ else ''}: "
                                      f"{self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | kep cao hon dinh dau {100 * tren_:+.1f} cm | con {100 * ne_:.1f} cm "
                                      f"| de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) | R1 arm {arm[1]:.3f}", flush=True)
                                self.giu_P[0] = BP[0, :2].copy()
                                self.b5_qd_g1 = None
                                if self.xt_pha == "B5_QD_TRUOC":
                                    self.events.append("B5_QD_TRUOC_XONG")
                                    self.xt_pha, self.xt_t0 = "B5_QD_QUA", t
                                else:
                                    if f_ <= -B5_QD_SAU_MIN:
                                        print(f"[QD] t={t:.1f} KEP SAU DINH DAU {100 * -f_:.1f} cm -> 4) HA NHANH", flush=True)
                                    else:
                                        print(f"[QD] t={t:.1f} QUA {B5_QD_HA_T:.0f} s KEP CHUA SAU DINH DAU (truoc {f_:+.3f}) -> VAN HA NHANH", flush=True)
                                    self.b5_l0[0] = float(lift[0])
                                    self.events.append("B5_BAT_DAU_HA")
                                    if B5_QD_MOC_HA and LUU_MOC:
                                        self.luu_moc(B5_QD_MOC_HA)
                                    self.b5_ha_n = 0
                                    self.xt_pha, self.xt_t0 = "B5_HA", t
                    elif B5_DEMO and (self.xt_pha == "B5_DI" or self.xt_pha.startswith("B5_DM_")):   # duong di kieu demo7 (12/11)
                        cd_ = self.cach_dau(g[0], zc[0])
                        dh_ = np.asarray(g[0][:2], dtype=float) - np.array(B5_DAU, dtype=float)
                        H_ = np.array(B5_DAU, dtype=float)
                        T1_ = H_ + B5_DM_TRUOC[0] * fw_ + B5_DM_TRUOC[1] * ng_
                        T2_ = H_ + B5_DM_SAU[0] * fw_ + B5_DM_SAU[1] * ng_
                        if self.xt_pha == "B5_DI":
                            self.b5_dm_d0, self.b5_dm_n = cd_, 0
                            print(f"[DM] t={t:.1f} BAT DAU (kieu demo7, ben TRAI dau): {self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | lift0 {lift[0]:.3f} "
                                  f"| R1 arm {arm[1]:.3f} lift {lift[1]:.3f} -> 1) TRUOC ({B5_DM_TRUOC[0]:+.2f},{B5_DM_TRUOC[1]:+.2f}) lift {B5_DM_LIFT[0]}", flush=True)
                            self.xt_pha, self.xt_t0, k = "B5_DM_TRUOC", t, 0.0
                        if k >= 0.25 * (self.b5_dm_n + 1) and LUU_MOC:          # do lo co (runner) moi 0.25 s
                            self.b5_dm_n += 1
                            self.hat_can = f"moc_b5_dm{self.b5_dm_n:02d}"
                        if cd_ < B5_SAT_DMIN and cd_ < self.b5_dm_d0 - 0.002:
                            print(f"[DM] t={t:.1f} CANH BAO {self.xt_pha}: kep0 cach dau {cd_:.3f} < {B5_SAT_DMIN} va gan hon luc bat dau ({self.b5_dm_d0:.3f}) "
                                  f"-> DUNG, KHONG HA | {self.mo_ta_kep(g[0], zc[0], fw_, ng_)}", flush=True)
                            self.giu_P[0] = BP[0, :2].copy()
                            self.b5_l0[0] = float(lift[0])
                            self.events.append("B5_DM_DUNG")
                            self.xt_pha, self.xt_t0 = "B5_DUNG", t
                        elif self.xt_pha == "B5_DM_TRUOC":
                            lt[0] = B5_DM_LIFT[0]
                            e_ = T1_ - np.asarray(g[0][:2], dtype=float)
                            self.giu_P[0] = BP[0, :2] + min(1.0, 0.05 / max(float(np.hypot(*e_)), 1e-6)) * e_
                            if int(t * 10) % 5 == 0:
                                print(f"[DM] t={t:.1f} TRUOC: {self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | con {100 * float(np.hypot(*e_)):.1f} cm | lift0 {lift[0]:.3f}", flush=True)
                            if (float(np.hypot(*e_)) < 0.015 and abs(B5_DM_LIFT[0] - lift[0]) < LIFT_TOL) or k > 10.0:
                                print(f"[DM] t={t:.1f} 1) TRUOC xong sau {k:.1f} s{' (HET GIO)' if k > 10.0 else ''}: {self.mo_ta_kep(g[0], zc[0], fw_, ng_)} "
                                      f"| con {100 * float(np.hypot(*e_)):.1f} cm | lift0 {lift[0]:.3f} -> 2) LUI ra sau ben trai dau trong {B5_DM_T} s, lift -> {B5_DM_LIFT[1]}", flush=True)
                                self.events.append("B5_DM_TRUOC_XONG")
                                self.b5_dm_g1 = np.asarray(g[0][:2], dtype=float).copy()
                                self.xt_pha, self.xt_t0 = "B5_DM_LUI", t
                        elif self.xt_pha == "B5_DM_LUI":
                            f_ = min(1.0, k / max(B5_DM_T, 1e-3))
                            Tt_ = self.b5_dm_g1 + f_ * (T2_ - self.b5_dm_g1)
                            lt[0] = B5_DM_LIFT[0] + f_ * (B5_DM_LIFT[1] - B5_DM_LIFT[0])
                            e_ = Tt_ - np.asarray(g[0][:2], dtype=float)
                            ff_ = (T2_ - self.b5_dm_g1) / max(B5_DM_T, 1e-3) if f_ < 1.0 else np.zeros(2)
                            v_ = ff_ + 3.0 * e_
                            drive(a, 0, float(v_[0]), float(v_[1]), yaw[0], B5_DM_VMAX)       # nhanh hon gioi han 0.10 chung
                            self.giu_P[0] = BP[0, :2].copy()
                            print(f"[DM] t={t:.2f} LUI k={k:.2f}: {self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | lech dich tuc thoi {100 * float(np.hypot(*e_)):.1f} cm "
                                  f"| lift0 {lift[0]:.3f} (dich {lt[0]:.3f})", flush=True) if int(t * 20) % 4 == 0 else None
                            e2_ = float(np.hypot(*(T2_ - np.asarray(g[0][:2], dtype=float))))
                            if (f_ >= 1.0 and e2_ < 0.03) or k > B5_DM_T + 2.0:
                                print(f"[DM] t={t:.1f} 2) LUI xong sau {k:.2f} s: {self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | con {100 * e2_:.1f} cm toi dich "
                                      f"| lift0 {lift[0]:.3f} -> 3) HA NHANH", flush=True)
                                self.giu_P[0] = BP[0, :2].copy()
                                self.b5_l0[0] = float(lift[0])
                                self.events.append("B5_BAT_DAU_HA")
                                self.b5_ha_n = 0
                                self.xt_pha, self.xt_t0 = "B5_HA", t
                    elif self.xt_pha.startswith("B5_VONG_"):            # dua kep R0 ra sau lung (12/11)
                        cd_ = self.cach_dau(g[0], zc[0])
                        dh_ = np.asarray(g[0][:2], dtype=float) - np.array(B5_DAU, dtype=float)
                        lt[0] = self.b5_l0[0]
                        if cd_ < B5_SAT_DMIN and cd_ < self.b5_vong_d0 - 0.002 and self.xt_pha != "B5_VONG_R1":
                            print(f"[VONG] t={t:.1f} CANH BAO {self.xt_pha}: kep0 cach dau {cd_:.3f} < {B5_SAT_DMIN} va gan hon luc bat dau ({self.b5_vong_d0:.3f}) "
                                  f"-> DUNG, KHONG HA | {self.mo_ta_kep(g[0], zc[0], fw_, ng_)}", flush=True)
                            self.giu_P[0] = BP[0, :2].copy()
                            self.events.append("B5_VONG_DUNG")
                            self.xt_pha, self.xt_t0 = "B5_DUNG", t
                        elif self.xt_pha == "B5_VONG_R1":                  # R1 lam truoc (rut) hoac bat dau (ha) roi R0 di
                            if getattr(self, "vao_lai", False):            # vua NAP MOC: vi tri kep doi -> do lai khoang cach bat dau
                                self.vao_lai = False
                                print(f"[VONG] t={t:.1f} NAP MOC: kep cach dau luc luu {self.b5_vong_d0:.3f} -> DO LAI {cd_:.3f} | "
                                      f"{self.mo_ta_kep(g[0], zc[0], fw_, ng_)}", flush=True)
                                self.b5_vong_d0 = cd_
                            if B5_VONG_R1 == "rut":
                                self.b5_arm[1] = B5_R1_RUT_V
                                a[1, 4] = -1.0 if arm[1] > B5_R1_RUT_V + 0.01 else a[1, 4]
                                xong_ = arm[1] <= B5_R1_RUT_V + 0.02 or k > 4.0
                            else:
                                if B5_VONG_R1 == "ha":
                                    self.b5_l0[1] = self.b5_vong_l1 - B5_VONG_R1_HA
                                xong_ = True
                            if xong_:
                                print(f"[VONG] t={t:.1f} R1 '{B5_VONG_R1}' xong: arm1 {arm[1]:.3f} lift1 {lift[1]:.3f} (dich {self.b5_l0[1]:.3f}) | "
                                      f"{self.mo_ta_kep(g[0], zc[0], fw_, ng_)} -> R0 NGANG", flush=True)
                                self.xt_pha, self.xt_t0 = "B5_VONG_NGANG", t
                        elif self.xt_pha in ("B5_VONG_NGANG", "B5_VONG_LUI"):
                            f0_ = float(dh_ @ fw_) if self.xt_pha == "B5_VONG_NGANG" else B5_VONG_DICH[0]
                            if self.xt_pha == "B5_VONG_NGANG":
                                if getattr(self, "b5_vong_f0", None) is None or k < 0.06:
                                    self.b5_vong_f0 = f0_
                                f0_ = self.b5_vong_f0
                            Tg_ = np.array(B5_DAU, dtype=float) + f0_ * fw_ + B5_VONG_DICH[1] * ng_
                            e2_ = Tg_ - np.asarray(g[0][:2], dtype=float)
                            ne_ = float(np.hypot(*e2_))
                            self.giu_P[0] = BP[0, :2] + min(1.0, B5_VONG_DAN / max(ne_, 1e-6)) * e2_
                            if int(t * 10) % 10 == 0:
                                print(f"[VONG] t={t:.1f} {self.xt_pha}: {self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | con {100 * ne_:.1f} cm | arm0 {arm[0]:.3f} "
                                      f"| R1 arm {arm[1]:.3f} lift {lift[1]:.3f}", flush=True)
                            if ne_ < (B5_VONG_TOL if self.xt_pha == "B5_VONG_LUI" else 0.02) or k > B5_VONG_T:
                                toi_ = ne_ < B5_VONG_TOL
                                print(f"[VONG] t={t:.1f} {'NGANG' if self.xt_pha == 'B5_VONG_NGANG' else 'LUI'} xong sau {k:.1f} s{'' if toi_ else ' (HET GIO)'}: "
                                      f"{self.mo_ta_kep(g[0], zc[0], fw_, ng_)} | con {100 * ne_:.1f} cm", flush=True)
                                self.giu_P[0] = BP[0, :2].copy()
                                if self.xt_pha == "B5_VONG_NGANG":
                                    self.xt_pha, self.xt_t0 = "B5_VONG_LUI", t
                                elif toi_:
                                    print(f"[VONG] t={t:.1f} KEP TOI DICH SAU LUNG -> HA NHANH", flush=True)
                                    self.events.append("B5_BAT_DAU_HA")
                                    self.b5_ha_n = 0
                                    self.xt_pha, self.xt_t0 = "B5_HA", t
                                else:
                                    print(f"[VONG] t={t:.1f} KHONG TOI DICH -> KHONG HA", flush=True)
                                    self.events.append("B5_VONG_KHONG_TOI")
                                    if B5_MOC:
                                        self.luu_moc(B5_MOC + "_khong_ha")
                                    self.xt_pha, self.xt_t0 = "B5_DUNG", t
                    elif self.xt_pha.startswith("B5_SAT_"):           # duong vong toi canh dau (khong cat qua dau)
                        cd_ = self.cach_dau(g[0], zc[0])
                        dh_ = np.asarray(g[0][:2], dtype=float) - np.array(B5_DAU, dtype=float)
                        f_, l_ = float(dh_ @ fw_), float(dh_ @ ng_)
                        lt[0] = self.b5_l0[0]
                        if getattr(self, "b5_sat_d0", None) is None:
                            self.b5_sat_d0 = cd_
                        dp_ = self.b5_sat_d0
                        giam_ = cd_ < dp_ - 0.002          # 12/11: chan khi kep GAN dau hon LUC BAT DAU di vong (cho phep xuat phat < 8 cm)
                        if cd_ < B5_SAT_DMIN and giam_ and not getattr(self, "b5_sat_canh", False):
                            self.b5_sat_canh = True
                            print(f"[B5] t={t:.1f} CANH BAO {self.xt_pha}: kep0 cach dau {cd_:.3f} m < {B5_SAT_DMIN} va GAN hon luc bat dau ({dp_:.3f}) -> DUNG, KHONG HA", flush=True)
                            self.giu_P[0] = BP[0, :2].copy()
                            self.events.append("B5_SAT_DUNG")
                            self.xt_pha, self.xt_t0 = "B5_DUNG", t
                        elif self.xt_pha == "B5_SAT_NANG":
                            lt[0] = self.b5_sat_lift
                            if t - self.b5_sat_lt0 >= 1.0:                       # dung nang neu lift khong tang them (cham gioi han)
                                ket_ = lift[0] - self.b5_sat_lp < 0.005
                                self.b5_sat_lp, self.b5_sat_lt0 = float(lift[0]), t
                            else:
                                ket_ = False
                            if abs(self.b5_sat_lift - lift[0]) < LIFT_TOL or ket_ or k > 8.0:
                                tren_ = zc[0] >= B5_DAU_Z + B5_DAU_CAO + B5_SAT_TREN - 0.005
                                print(f"[B5] t={t:.1f} 1) NANG xong sau {k:.1f} s: lift0 {lift[0]:.3f} kep0 z {zc[0]:.3f} -> "
                                      f"{'CAO HON dinh dau ' + str(B5_SAT_TREN) if tren_ else 'KHONG du cao (lift toi da) -> vong sang ben'} | cach dau {cd_:.3f}", flush=True)
                                self.b5_l0[0] = float(lift[0])
                                self.xt_pha, self.xt_t0 = "B5_SAT_NGANG", t
                        elif self.xt_pha in ("B5_SAT_NGANG", "B5_SAT_LUI"):
                            if self.xt_pha == "B5_SAT_NGANG":
                                Tg_ = np.array(B5_DAU, dtype=float) + self.b5_sat_f0 * fw_ + self.b5_sat_ben * abs(B5_SAT_REL[1]) * ng_
                            else:
                                Tg_ = self.b5_sat_T
                            e2_ = Tg_ - np.asarray(g[0][:2], dtype=float)
                            st_ = min(1.0, 0.05 / max(float(np.hypot(*e2_)), 1e-6))            # dich tung nac 5 cm theo duong thang
                            self.giu_P[0] = BP[0, :2] + st_ * e2_
                            if int(t * 10) % 5 == 0:
                                print(f"[B5] t={t:.1f} {self.xt_pha}: kep0 truoc {f_:+.3f} trai {l_:+.3f} z {zc[0]:.3f} | cach dau {cd_:.3f}", flush=True)
                            if float(np.hypot(*e2_)) < 0.015 or k > 10.0:
                                print(f"[B5] t={t:.1f} {'2) NGANG' if self.xt_pha == 'B5_SAT_NGANG' else '3) LUI'} xong sau {k:.1f} s: kep0 truoc {f_:+.3f} trai {l_:+.3f} "
                                      f"z {zc[0]:.3f} lech {100 * float(np.hypot(*e2_)):.1f} cm | cach dau {cd_:.3f}", flush=True)
                                self.giu_P[0] = BP[0, :2].copy()
                                self.xt_pha, self.xt_t0 = ("B5_SAT_LUI" if self.xt_pha == "B5_SAT_NGANG" else "B5_SAT_VE"), t
                        elif self.xt_pha == "B5_SAT_VE":                      # lift ve B5_LIFT (1.13)
                            lt[0] = B5_LIFT
                            if abs(B5_LIFT - lift[0]) < LIFT_TOL or k > 6.0:
                                print(f"[B5] t={t:.1f} 4) lift ve xong: lift0 {lift[0]:.3f} kep0 ({g[0][0]:.3f},{g[0][1]:.3f}) z {zc[0]:.3f} truoc {f_:+.3f} trai {l_:+.3f} "
                                      f"| cach dau {cd_:.3f} -> 5) HA NHANH{' + R1 RUT ARM' if B5_R1_RUT else ''}", flush=True)
                                self.b5_l0[0] = B5_LIFT
                                self.events.append("B5_BAT_DAU_HA")
                                self.b5_ha_n = 0
                                if B5_R1_RUT:
                                    self.b5_arm[1] = B5_R1_RUT_V
                                    self.b5_r1_rut_dang = True
                                self.xt_pha, self.xt_t0 = "B5_HA", t
                    elif self.xt_pha == "B5_HA":                       # ha nhanh het toc do
                        if B5_SAT or B5_VONG or B5_DEMO or B5_QD:
                            if k >= 0.1 * (getattr(self, "b5_ha_n", 0) + 1) and LUU_MOC:
                                self.b5_ha_n = getattr(self, "b5_ha_n", 0) + 1
                                self.hat_can = f"moc_b5_ha{self.b5_ha_n:02d}"
                                print(f"[HA] t={t:.2f} k={k:.2f} lift0 {lift[0]:.3f} kep0 ({g[0][0]:.3f},{g[0][1]:.3f}) z {zc[0]:.3f} arm0 {arm[0]:.3f} | "
                                      f"R1 arm {arm[1]:.3f} lift {lift[1]:.3f} kep1 {float(JP[1, 11]):.3f}", flush=True)
                            if getattr(self, "b5_r1_rut_dang", False):
                                a[1, 4] = -1.0 if arm[1] > B5_R1_RUT_V + 0.01 else a[1, 4]
                        lt[0] = B5_HA_Z
                        if lift[0] <= B5_HA_Z + LIFT_TOL or k > 4.0:
                            print(f"[B5] t={t:.1f} HA NHANH xong sau {k:.2f} s: lift0 {lift[0]:.3f}", flush=True)
                            self.events.append("B5_HA_XONG")
                            self.b5_l0[0] = B5_HA_Z
                            self.xt_pha, self.xt_t0 = "B5_GIU", t
                    elif self.xt_pha == "B5_GIU":
                        lt[0] = B5_HA_Z
                        if k >= B5_GIU:
                            self.events.append("B5_XONG")
                            print(f"[B5] t={t:.1f} XONG: lift ({lift[0]:.3f},{lift[1]:.3f}) kep0 z {zc[0]:.3f} de0 ({BP[0,0]:.2f},{BP[0,1]:.2f})", flush=True)
                            if B5_MOC:
                                self.luu_moc(B5_MOC)
                            self.xt_pha = "B5_DUNG"
                            if XO_SAU and not getattr(self, "xo_sau_dang", False):   # 25/11: qua dau + ha xong -> doan ket doi xung (xo_sau)
                                self.xo_sau_dang, self.xo_i, self.xo_bd = True, 0, None
                                self.xo_khoa0 = None
                                print(f"[XO] t={t:.1f} QD xong -> bat dau XO_SAU ({len(XO_SAU)} buoc)", flush=True)
                                if LUU_MOC:
                                    self.luu_moc("moc_sau_qd")
                                self.xt_pha, self.xt_t0 = "B5_XO_BUOC", t
                    else:
                        lt[0] = self.b5_l0[0]
                if B4 and self.xt_pha == "B2_DUNG":             # bat dau buoc 4 (sau khi nap moc_tay_vao_khe)
                    self.vao_lai = False
                    self.b4_P0 = [self.giu_P[0].copy(), self.giu_P[1].copy()]
                    self.b4_l0 = list(self.b2_lt)
                    self.b4_s, self.b4_moc = 0.0, 0
                    self.b4_arm = [float(arm[0]), float(arm[1])]
                    self.b4_tp, self.b4_cho_t, self.b4_cho, self.b4_lech_max = t, 0.0, False, [0.0, 0.0]
                    self.dung_ngoai = None
                    self.xt_pha, self.xt_t0, k = "B4_DI", t, 0.0
                    print(f"[B4] t={t:.1f} bat dau: doc cang tay {B4_TIEN} m, lift {B4_DZ:+.2f} m/m @ {B4_V} m/s, moc moi {B4_BUOC} m | "
                          f"lift ({lift[0]:.3f},{lift[1]:.3f}) de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f})", flush=True)
                if self.xt_pha.startswith("B4_"):
                    ps_ = np.radians(XT_YAW_NGUOI)
                    fw_ = np.array([np.sin(ps_), -np.cos(ps_)])
                    for r in (0, 1):
                        a[r, 4] = giu_arm_lenh(self.b4_arm[r], arm[r]) \
                            if (GIU_ARM and getattr(self, "b4_arm", None) is not None) else 0.0
                    if self.xt_pha == "B4_DI":
                        dmin_, dten_ = 9.0, ""
                        for r in (0, 1):
                            for ten_p, pp_ in B2_NGUOI.items():
                                d_ = float(np.hypot(*(BP[r, :2] - np.array(pp_, dtype=float))))
                                if d_ < dmin_:
                                    dmin_, dten_ = d_, f"R{r}-{ten_p}"
                        gan_ = dmin_ < B2_DMIN
                        dung_ = getattr(self, "dung_ngoai", None)       # CHI KHI PHAT TRIEN: chay_moc.py dat (kiem tay bang hat ao)
                        lech_ = [abs(self.b4_arm[r] - arm[r]) for r in (0, 1)]
                        lmax_ = getattr(self, "b4_lech_max", [0.0, 0.0])
                        self.b4_lech_max = [max(lmax_[r], lech_[r]) for r in (0, 1)]
                        dt_ = max(0.0, t - getattr(self, "b4_tp", t))
                        self.b4_tp = t
                        cho_ = GIU_ARM and ARM_LECH > 0 and max(lech_) > (0.6 if getattr(self, "b4_cho", False) else 0.75) * ARM_LECH
                        if cho_ and not getattr(self, "b4_cho", False):
                            self.b4_cho_t0 = t
                        if cho_ and t - getattr(self, "b4_cho_t0", t) > ARM_CHO_MAX and not dung_:
                            dung_ = f"ARM KHONG VE DUOC (lech ({100 * lech_[0]:.1f},{100 * lech_[1]:.1f}) cm sau {ARM_CHO_MAX:.0f} s)"
                        if cho_ != getattr(self, "b4_cho", False):
                            print(f"[B4] t={t:.1f} {'DUNG TIEN cho arm' if cho_ else 'TIEN lai'}: arm lech ({100 * lech_[0]:.1f},{100 * lech_[1]:.1f}) cm "
                                  f"| s {100 * getattr(self, 'b4_s', 0.0):.1f} cm", flush=True)
                            self.b4_cho = cho_
                        if cho_:
                            self.b4_cho_t = getattr(self, "b4_cho_t", 0.0) + dt_
                        if not gan_ and not dung_:
                            if ARM_LECH > 0 and GIU_ARM:
                                if not cho_:
                                    self.b4_s = min(B4_TIEN, self.b4_s + B4_V * dt_)
                            else:
                                self.b4_s = min(B4_TIEN, k * B4_V)
                            for r in (0, 1):
                                self.giu_P[r] = self.b4_P0[r] - self.b4_s * fw_
                        lt = [self.b4_l0[r] + B4_DZ * self.b4_s for r in (0, 1)]
                        mv_ = min(float(np.hypot(*(BP[r, :2] - self.b4_P0[r]))) for r in (0, 1))
                        if mv_ >= (self.b4_moc + 1) * B4_BUOC - 0.003:             # moi b4_buoc m (theo de THAT) luu 1 moc
                            self.b4_moc += 1
                            cm4_ = int(round(100 * self.b4_moc * B4_BUOC))
                            ten_m = f"moc_b4_{cm4_:02d}"
                            print(f"[B4] t={t:.1f} {ten_m}: de da di ({100 * float(np.hypot(*(BP[0, :2] - self.b4_P0[0]))):.1f},"
                                  f"{100 * float(np.hypot(*(BP[1, :2] - self.b4_P0[1]))):.1f}) cm | lift ({lift[0]:.3f},{lift[1]:.3f}) "
                                  f"kep z ({zc[0]:.3f},{zc[1]:.3f}) | 2 kep {np.hypot(*(g[0] - g[1])):.3f} m | gan nguoi {dmin_:.3f} ({dten_}) | "
                                  f"arm ({arm[0]:.3f},{arm[1]:.3f}) lech ({100 * lech_[0]:.1f},{100 * lech_[1]:.1f}) max "
                                  f"({100 * self.b4_lech_max[0]:.1f},{100 * self.b4_lech_max[1]:.1f}) cm", flush=True)
                            self.events.append(f"B4_{cm4_:02d}")
                            mb_ = int(round(100 * B4_MOC_BUOC))
                            if mb_ > 0 and cm4_ % mb_ != 0:
                                if LUU_MOC:
                                    self.hat_can = ten_m                   # chi luu vi tri hat ao (chay_moc.py)
                            else:
                                self.luu_moc(ten_m)
                        eb = max(float(np.hypot(*(self.giu_P[r] - BP[r, :2]))) for r in (0, 1))
                        if gan_ or dung_ or (self.b4_s >= B4_TIEN and eb < 0.01) \
                                or k > B4_TIEN / max(B4_V, 1e-3) + 8.0 + getattr(self, "b4_cho_t", 0.0):
                            if gan_:
                                for r in (0, 1):
                                    self.giu_P[r] = BP[r, :2].copy()
                            self.b4_lt = [float(x) for x in lt]
                            if dung_:
                                for r in (0, 1):
                                    self.giu_P[r] = BP[r, :2].copy()
                            print(f"[B4] t={t:.1f} DI xong{' (DUNG: GAN NGUOI ' + dten_ + ')' if gan_ else ''}"
                                  f"{' (DUNG: ' + dung_ + ')' if dung_ else ''}: s {100 * self.b4_s:.1f} cm | "
                                  f"arm lech max ({100 * self.b4_lech_max[0]:.1f},{100 * self.b4_lech_max[1]:.1f}) cm, cho {getattr(self, 'b4_cho_t', 0.0):.1f} s | "
                                  f"de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) | lift ({lift[0]:.3f},{lift[1]:.3f})", flush=True)
                            self.events.append("B4_DI_XONG")
                            self.xt_pha, self.xt_t0 = "B4_GIU", t
                    else:
                        lt = list(getattr(self, "b4_lt", self.b4_l0))
                        if self.xt_pha == "B4_GIU" and k >= B4_GIU:
                            self.events.append("B4_XONG")
                            self.xt_pha = "B4_DUNG"
                if B6 and self.xt_pha == "B4_DUNG":             # bat dau buoc 6 (sau B4): di theo canh tay tren
                    self.b6_P0 = [BP[0, :2].copy(), BP[1, :2].copy()]
                    self.giu_P = [BP[0, :2].copy(), BP[1, :2].copy()]
                    self.b6_l0 = [float(x) for x in getattr(self, "b4_lt", [lift[0], lift[1]])]
                    self.b6_u, self.b6_doc = [], []
                    for r in (0, 1):
                        el_, sh_ = np.array(B6_TAY[r][0]), np.array(B6_TAY[r][1])
                        h_ = float(np.hypot(*(sh_[:2] - el_[:2])))
                        self.b6_u.append((sh_[:2] - el_[:2]) / h_)
                        self.b6_doc.append(float(sh_[2] - el_[2]) / h_)
                    self.b6_s, self.b6_moc, self.b6_tp = 0.0, 0, t
                    self.b6_lech_max = [0.0, 0.0]
                    self.dung_ngoai = None
                    self.xt_pha, self.xt_t0, k = ("B6_NANG" if B6_NANG_TRUOC > 0 else "B6_DI"), t, 0.0
                    print(f"[B6] t={t:.1f} bat dau: theo canh tay tren {B6_TIEN} m @ {B6_V} m/s, nang truoc {B6_NANG_TRUOC} m | "
                          f"huong R0 ({self.b6_u[0][0]:+.2f},{self.b6_u[0][1]:+.2f}) doc {self.b6_doc[0]:+.3f} m/m, "
                          f"R1 ({self.b6_u[1][0]:+.2f},{self.b6_u[1][1]:+.2f}) doc {self.b6_doc[1]:+.3f} m/m | "
                          f"lift ({lift[0]:.3f},{lift[1]:.3f}) arm ({arm[0]:.3f},{arm[1]:.3f}) 2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                if B6 and B6_TIEP and getattr(self, "vao_lai", False) and self.xt_pha.startswith("B6_"):   # nap moc_gan_vai -> di tiep
                    self.vao_lai = False
                    self.b6_P0 = [BP[0, :2].copy(), BP[1, :2].copy()]
                    self.giu_P = [BP[0, :2].copy(), BP[1, :2].copy()]
                    self.b6_l0 = [float(x) for x in getattr(self, "b6_lt", [lift[0], lift[1]])]
                    self.b6_s, self.b6_moc, self.b6_tp = 0.0, 0, t
                    self.dung_ngoai = None
                    self.xt_pha, self.xt_t0, k = ("B6_NT" if B6_NT else "B6_DI"), t, 0.0
                    self.b6_nt_n, self.b6_nt_xong = 0, None
                    if B6_NT:
                        print(f"[B6] t={t:.1f} NANG THANG: 2 de dung yen, lift +{B6_NT_V} m/s toi {B6_NT_MAX} | lift ({lift[0]:.3f},{lift[1]:.3f})", flush=True)
                    print(f"[B6] t={t:.1f} DI TIEP (b6_tiep) {B6_TIEN} m theo canh tay tren, dung khi runner bao 2 ban tay ra khoi cua tay ao | "
                          f"lift ({lift[0]:.3f},{lift[1]:.3f}) arm ({arm[0]:.3f},{arm[1]:.3f}) de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f})", flush=True)
                if self.xt_pha.startswith("B6_"):
                    ref_ = getattr(self, "b4_arm", None) or [float(arm[0]), float(arm[1])]
                    for r in (0, 1):
                        a[r, 4] = giu_arm_lenh(ref_[r], arm[r]) if GIU_ARM else 0.0
                    lech_ = [abs(ref_[r] - arm[r]) for r in (0, 1)]
                    self.b6_lech_max = [max(self.b6_lech_max[r], lech_[r]) for r in (0, 1)]
                    l1_ = [self.b6_l0[r] + B6_NANG_TRUOC for r in (0, 1)]
                    if self.xt_pha == "B6_NANG":
                        f_ = min(1.0, k * 0.02 / max(B6_NANG_TRUOC, 1e-6))
                        lt = [self.b6_l0[r] + f_ * B6_NANG_TRUOC for r in (0, 1)]
                        if (f_ >= 1.0 and all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1))) or k > B6_NANG_TRUOC / 0.02 + 5.0:
                            print(f"[B6] t={t:.1f} NANG truoc xong: lift ({lift[0]:.3f},{lift[1]:.3f}) kep z ({zc[0]:.3f},{zc[1]:.3f}) | "
                                  f"arm lech ({100 * lech_[0]:.1f},{100 * lech_[1]:.1f}) cm", flush=True)
                            self.events.append("B6_NANG_XONG")
                            self.luu_moc("moc_b6_00")
                            self.b6_tp = t
                            self.xt_pha, self.xt_t0 = "B6_DI", t
                    elif self.xt_pha == "B6_DI":
                        dmin_, dten_ = 9.0, ""
                        for r in (0, 1):
                            for ten_p, pp_ in B2_NGUOI.items():
                                d_ = float(np.hypot(*(BP[r, :2] - np.array(pp_, dtype=float))))
                                if d_ < dmin_:
                                    dmin_, dten_ = d_, f"R{r}-{ten_p}"
                        dung_ = getattr(self, "dung_ngoai", None)       # CHI KHI PHAT TRIEN: chay_moc.py (kiem tay)
                        if dmin_ < B2_DMIN and not dung_:
                            dung_ = f"GAN NGUOI {dten_} {dmin_:.3f} m"
                        if max(lech_) > B6_ARM_MAX and not dung_:
                            dung_ = f"ARM LECH ({100 * lech_[0]:.1f},{100 * lech_[1]:.1f}) cm > {100 * B6_ARM_MAX:.0f}"
                        dt_ = max(0.0, t - self.b6_tp)
                        self.b6_tp = t
                        if not dung_:
                            self.b6_s = min(B6_TIEN, self.b6_s + B6_V * dt_)
                            for r in (0, 1):
                                self.giu_P[r] = self.b6_P0[r] + self.b6_s * self.b6_u[r]
                        lt = [l1_[r] + self.b6_doc[r] * self.b6_s for r in (0, 1)]
                        mv_ = min(float(np.hypot(*(BP[r, :2] - self.b6_P0[r]))) for r in (0, 1))
                        if mv_ >= (self.b6_moc + 1) * B4_BUOC - 0.003:
                            self.b6_moc += 1
                            cm6_ = int(round(100 * self.b6_moc * B4_BUOC))
                            ten_m = f"{B6_TEN}_{cm6_:02d}"
                            print(f"[B6] t={t:.1f} {ten_m}: de da di ({100 * float(np.hypot(*(BP[0, :2] - self.b6_P0[0]))):.1f},"
                                  f"{100 * float(np.hypot(*(BP[1, :2] - self.b6_P0[1]))):.1f}) cm | lift ({lift[0]:.3f},{lift[1]:.3f}) "
                                  f"kep z ({zc[0]:.3f},{zc[1]:.3f}) | 2 kep {np.hypot(*(g[0] - g[1])):.3f} m | gan nguoi {dmin_:.3f} ({dten_}) | "
                                  f"arm ({arm[0]:.3f},{arm[1]:.3f}) lech ({100 * lech_[0]:.1f},{100 * lech_[1]:.1f}) max "
                                  f"({100 * self.b6_lech_max[0]:.1f},{100 * self.b6_lech_max[1]:.1f}) cm", flush=True)
                            self.events.append(f"B6_{cm6_:02d}")
                            mb_ = int(round(100 * B4_MOC_BUOC))
                            if mb_ > 0 and cm6_ % mb_ != 0:
                                if LUU_MOC:
                                    self.hat_can = ten_m
                            else:
                                self.luu_moc(ten_m)
                        eb = max(float(np.hypot(*(self.giu_P[r] - BP[r, :2]))) for r in (0, 1))
                        if dung_ or (self.b6_s >= B6_TIEN and eb < 0.01) or k > B6_TIEN / max(B6_V, 1e-3) + 8.0:
                            for r in (0, 1):
                                self.giu_P[r] = BP[r, :2].copy()
                            self.b6_lt = [float(x) for x in lt]
                            print(f"[B6] t={t:.1f} DI xong{' (DUNG: ' + dung_ + ')' if dung_ else ''}: s {100 * self.b6_s:.1f} cm | "
                                  f"arm lech max ({100 * self.b6_lech_max[0]:.1f},{100 * self.b6_lech_max[1]:.1f}) cm | lift ({lift[0]:.3f},{lift[1]:.3f}) "
                                  f"| de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) | 2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                            self.events.append("B6_DI_XONG")
                            self.b6_ly = dung_ or ""                 # ly do dung (B5 khong tu chay neu tay da ra khoi khe)
                            if B6_MOC:
                                self.luu_moc(B6_MOC)
                            self.xt_pha, self.xt_t0 = "B6_GIU", t
                    elif self.xt_pha == "B6_NT":                       # nang thang gau len (2 de dung yen)
                        lt = [min(B6_NT_MAX, self.b6_l0[r] + B6_NT_V * k) for r in (0, 1)]
                        if k >= 0.25 * (self.b6_nt_n + 1) and LUU_MOC:
                            self.b6_nt_n += 1
                            self.hat_can = f"{B6_TEN}_{self.b6_nt_n:02d}"
                        if int(t * 10) % 5 == 0:
                            print(f"[B6] t={t:.1f} NT k={k:.1f}: lift ({lift[0]:.3f},{lift[1]:.3f}) dich ({lt[0]:.3f},{lt[1]:.3f}) kep z ({zc[0]:.3f},{zc[1]:.3f}) "
                                  f"| 2 kep {np.hypot(*(g[0] - g[1])):.3f} m | arm ({arm[0]:.3f},{arm[1]:.3f}) lech ({100 * lech_[0]:.1f},{100 * lech_[1]:.1f}) cm", flush=True)
                        dung_ = getattr(self, "dung_ngoai", None)
                        if max(lech_) > B6_ARM_MAX and not dung_:
                            dung_ = f"ARM LECH ({100 * lech_[0]:.1f},{100 * lech_[1]:.1f}) cm > {100 * B6_ARM_MAX:.0f}"
                        if all(lt[r] >= B6_NT_MAX - 1e-6 for r in (0, 1)) and self.b6_nt_xong is None:
                            self.b6_nt_xong = t
                        if dung_ or (self.b6_nt_xong is not None and t - self.b6_nt_xong > 2.0) or k > 25.0:
                            self.b6_lt = [float(lift[0]), float(lift[1])]
                            print(f"[B6] t={t:.1f} NANG THANG xong sau {k:.1f} s{' (DUNG: ' + dung_ + ')' if dung_ else ''}: lift ({lift[0]:.3f},{lift[1]:.3f}) "
                                  f"kep z ({zc[0]:.3f},{zc[1]:.3f}) | 2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                            self.events.append("B6_DI_XONG")
                            if B6_MOC:
                                self.luu_moc(B6_MOC)
                            self.xt_pha, self.xt_t0 = "B6_GIU", t
                    else:
                        lt = list(getattr(self, "b6_lt", l1_))
                        if self.xt_pha == "B6_GIU" and k >= B6_GIU:
                            self.events.append("B6_XONG")
                            self.xt_pha = "B6_DUNG"
                            if "RA KHOI KHE" in getattr(self, "b6_ly", ""):
                                print(f"[TREO] t={t:.1f} B6: TAY DA RA KHOI KHE -> VAN sang B5 (truoc day dung yen mai)", flush=True)
                if B3 and self.xt_pha == "B2_DUNG":             # bat dau buoc 3 (sau khi nap moc_tay_vao_khe)
                    self.vao_lai = False
                    self.b3_P0 = [self.giu_P[0].copy(), self.giu_P[1].copy()]
                    self.b3_l0 = list(self.b2_lt)
                    self.b3_f = 0.0
                    self.xt_pha, self.xt_t0, k = "B3_TIEN", t, 0.0
                    print(f"[B3] t={t:.1f} bat dau: tien {B3_TIEN} m + nang {B3_NANG} m @ {B3_V} m/s | lift ({lift[0]:.3f},{lift[1]:.3f}) "
                          f"de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) 2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                if self.xt_pha.startswith("B3_"):
                    ps_ = np.radians(XT_YAW_NGUOI)
                    fw_ = np.array([np.sin(ps_), -np.cos(ps_)])
                    for r in (0, 1):
                        a[r, 4] = 0.0                         # arm giu nguyen
                    if self.xt_pha == "B3_TIEN":
                        dmin_, dten_ = 9.0, ""
                        for r in (0, 1):
                            for ten_p, pp_ in B2_NGUOI.items():
                                d_ = float(np.hypot(*(BP[r, :2] - np.array(pp_, dtype=float))))
                                if d_ < dmin_:
                                    dmin_, dten_ = d_, f"R{r}-{ten_p}"
                        gan_ = dmin_ < B2_DMIN
                        if not gan_:
                            self.b3_f = min(1.0, k * B3_V / max(B3_TIEN, 1e-6))
                            for r in (0, 1):
                                self.giu_P[r] = self.b3_P0[r] - self.b3_f * B3_TIEN * fw_
                        eb = max(float(np.hypot(*(self.giu_P[r] - BP[r, :2]))) for r in (0, 1))
                        lt = [self.b3_l0[r] + self.b3_f * B3_NANG for r in (0, 1)]
                        if gan_ or (self.b3_f >= 1.0 and eb < 0.01 and all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1))) \
                                or k > B3_TIEN / max(B3_V, 1e-3) + 6.0:
                            if gan_:
                                for r in (0, 1):
                                    self.giu_P[r] = BP[r, :2].copy()
                            self.b3_lt = [float(x) for x in lt]
                            mv_ = [float(np.hypot(*(BP[r, :2] - self.b3_P0[r]))) for r in (0, 1)]
                            print(f"[B3] t={t:.1f} TIEN xong: tien ({100 * mv_[0]:.1f},{100 * mv_[1]:.1f}) cm{' (DUNG: GAN NGUOI)' if gan_ else ''} | "
                                  f"gan nhat {dmin_:.3f} m ({dten_}) | lift ({lift[0]:.3f},{lift[1]:.3f}) kep z ({zc[0]:.3f},{zc[1]:.3f}) | "
                                  f"de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) | 2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                            self.events.append("B3_TIEN_XONG")
                            self.xt_pha, self.xt_t0 = "B3_GIU", t
                    else:
                        lt = list(getattr(self, "b3_lt", self.b3_l0))
                        if self.xt_pha == "B3_GIU" and k >= B3_GIU:
                            print(f"[B3] t={t:.1f} XONG: kep z ({zc[0]:.3f},{zc[1]:.3f}) 2 kep {np.hypot(*(g[0] - g[1])):.3f} m | "
                                  f"de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f})", flush=True)
                            self.events.append("B3_XONG")
                            if B3_MOC:
                                self.luu_moc(B3_MOC)
                            self.xt_pha = "B3_DUNG"
                if getattr(self, "vao_lai", False) and self.xt_pha.startswith("B2_"):    # nap tu moc (vd moc_lui_de) voi json moi
                    self.vao_lai = False
                    if B2_CHUAN and self.xt_pha in ("B2_NANG", "B2_RUT", "B2_DE"):   # moc luu luc dang rut/lui -> di toi tu the chuan
                        self.xt_pha, self.xt_t0, k = "B2_CHUAN", t, 0.0
                        self.b2_tp = t
                        print(f"[B2] t={t:.1f} nap lai tu moc -> B2_CHUAN | lift ({lift[0]:.3f},{lift[1]:.3f}) arm ({arm[0]:.3f},{arm[1]:.3f})", flush=True)
                    if self.xt_pha in ("B2_GIU", "B2_NANG2", "B2_HA"):
                        sau_ = (["B2_HA", "B2_NANG2"] if B2_HA_TRUOC else ["B2_NANG2", "B2_HA"])
                        sau_ = [x_ for x_ in sau_ if (B2_HA if x_ == "B2_HA" else B2_NANG2) > 0] + ["B2_GIU"]
                        self.xt_pha, self.xt_t0, k = sau_[0], t, 0.0
                        self.b2_tp = t
                        print(f"[B2] t={t:.1f} nap lai tu moc -> {self.xt_pha} | lift ({lift[0]:.3f},{lift[1]:.3f})", flush=True)
                if self.xt_pha.startswith("B2_"):
                    ps_ = np.radians(XT_YAW_NGUOI)
                    fw_ = np.array([np.sin(ps_), -np.cos(ps_)])
                    dtb = max(0.0, t - self.b2_tp)
                    self.b2_tp = t
                    ph_ = self.xt_pha
                    s_rut = self.b2_s
                    lt = list(self.b2_lt)

                    def b2_sau(ten_xong, t_):                   # thu tu: NANG -> RUT -> DE -> NANG2 -> HA -> GIU
                        ds_ = ["B2_NANG", "B2_CHUAN", "B2_RUT", "B2_DE"] + (["B2_HA", "B2_NANG2"] if B2_HA_TRUOC else ["B2_NANG2", "B2_HA"]) + ["B2_GIU"]
                        co_ = {"B2_NANG": True, "B2_CHUAN": B2_CHUAN, "B2_RUT": not B2_CHUAN, "B2_DE": B2_DE > 0 and not B2_CHUAN,
                               "B2_NANG2": B2_NANG2 > 0, "B2_HA": B2_HA > 0, "B2_GIU": True}
                        for x_ in ds_[ds_.index(ten_xong) + 1:]:
                            if co_[x_]:
                                return x_
                        return "B2_GIU"

                    if ph_ == "B2_NANG":
                        lt = [self.b2_lt[r] + B2_NANG for r in (0, 1)]
                        if all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1)) or k > 6.0:
                            self.b2_lt = lt
                            self.xt_pha, self.xt_t0 = b2_sau(ph_, t), t
                            print(f"[B2] t={t:.1f} NANG xong: lift ({lift[0]:.3f},{lift[1]:.3f}) kep z ({zc[0]:.3f},{zc[1]:.3f})", flush=True)
                    elif ph_ == "B2_RUT":
                        s_rut = min(B2_RUT, B2_V * k)
                        het = [arm[r] <= B2_ARM_MIN + 0.003 for r in (0, 1)]
                        toi_ = B2_RUT_TOI is not None and float((gm - np.array(XT_TAY[:2], dtype=float)) @ fw_) <= B2_RUT_TOI
                        if toi_:
                            print(f"[B2] t={t:.1f} RUT: tam 2 kep cach dau ngon {100 * float((gm - np.array(XT_TAY[:2], dtype=float)) @ fw_):.1f} cm <= {100 * B2_RUT_TOI:.1f} -> dung rut", flush=True)
                        if (s_rut >= B2_RUT and max(np.hypot(*(self.b2_g0[r] - s_rut * fw_ - g[r])) for r in (0, 1)) < 0.01) \
                                or all(het) or toi_ or k > B2_RUT / max(B2_V, 1e-3) + 6.0:
                            self.b2_g0, self.b2_s, s_rut = [g[0].copy(), g[1].copy()], 0.0, 0.0     # giu kep tai cho tu day
                            self.xt_pha, self.xt_t0 = b2_sau(ph_, t), t
                            print(f"[B2] t={t:.1f} RUT xong: lui {100 * min(B2_RUT, B2_V * k):.1f} cm | arm ({arm[0]:.3f},{arm[1]:.3f}){' (HET ARM)' if any(het) else ''} | "
                                  f"kep R0 ({g[0][0]:.3f},{g[0][1]:.3f}) R1 ({g[1][0]:.3f},{g[1][1]:.3f}) 2 kep {np.hypot(*(g[0] - g[1])):.3f} m | "
                                  f"yaw ({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f})", flush=True)
                            self.events.append("B2_RUT_XONG")
                    elif ph_ == "B2_CHUAN":                 # 2 de + goc than + arm di thang toi TU THE CHUAN (theo nguoi)
                        if getattr(self, "b2c_t", None) != self.xt_t0:
                            self.b2c_t = self.xt_t0
                            ps_d = float(XT_YAW_NGUOI)
                            self.b2c_P0 = [BP[r, :2].copy() for r in (0, 1)]
                            self.b2c_y0 = [float(yaw[r]) for r in (0, 1)]
                            self.b2c_a0 = [float(arm[r]) for r in (0, 1)]
                            self.b2c_ref = list(self.b2c_a0)          # co san ngay buoc dau B2_CHUAN (truoc day loi AttributeError 1 buoc)
                            self.b2c_Pt = [nguoi_sang_the_gioi(B2_CHUAN_TT[r][0], B2_CHUAN_TT[r][1]) for r in (0, 1)]
                            self.b2c_yt = [float(wrap(np.radians(B2_CHUAN_TT[r][2] + ps_d))) for r in (0, 1)]
                            self.b2c_at = [float(B2_CHUAN_TT[r][3]) for r in (0, 1)]
                            dd_ = max(float(np.hypot(*(self.b2c_Pt[r] - self.b2c_P0[r]))) for r in (0, 1))
                            dy_ = max(abs(wrap(self.b2c_yt[r] - self.b2c_y0[r])) for r in (0, 1))
                            da_ = max(abs(self.b2c_at[r] - self.b2c_a0[r]) for r in (0, 1))
                            self.b2c_T = max(dd_ / max(B2_V, 1e-3), dy_ / B2_CHUAN_W, da_ / max(B2_V, 1e-3), 1.0)
                            fw0_ = np.array([np.sin(np.radians(ps_d)), -np.cos(np.radians(ps_d))])
                            le0_ = np.array([np.cos(np.radians(ps_d)), np.sin(np.radians(ps_d))])
                            dau_ = nguoi_sang_the_gioi(0.0, 0.0)
                            for r in (0, 1):
                                v_ = BP[r, :2] - dau_
                                dm_ = min(float(np.hypot(*(self.b2c_Pt[r] - np.array(pp_, dtype=float)))) for pp_ in B2_NGUOI.values())
                                print(f"[B2C] t={t:.1f} R{r}: de bay gio truoc {v_ @ fw0_:+.3f} trai {v_ @ le0_:+.3f} goc {np.degrees(wrap(yaw[r] - np.radians(ps_d))):+.1f} "
                                      f"arm {arm[r]:.3f} -> CHUAN truoc {B2_CHUAN_TT[r][0]:+.3f} trai {B2_CHUAN_TT[r][1]:+.3f} goc {B2_CHUAN_TT[r][2]:+.1f} arm {B2_CHUAN_TT[r][3]:.3f} "
                                      f"| di {100 * np.hypot(*(self.b2c_Pt[r] - BP[r, :2])):.1f} cm, quay {np.degrees(wrap(self.b2c_yt[r] - yaw[r])):+.1f} do "
                                      f"| dich cach diem nguoi gan nhat {dm_:.3f} m", flush=True)
                            print(f"[B2C] t={t:.1f} thoi gian du kien {self.b2c_T:.1f} s", flush=True)
                        s_ = min(1.0, k / self.b2c_T)
                        dmin_, dten_ = 9.0, ""
                        for r in (0, 1):
                            for ten_p, pp_ in B2_NGUOI.items():
                                d_ = float(np.hypot(*(BP[r, :2] - np.array(pp_, dtype=float))))
                                if d_ < dmin_:
                                    dmin_, dten_ = d_, f"R{r}-{ten_p}"
                        gan_ = dmin_ < B2_DMIN
                        if gan_:
                            for r in (0, 1):
                                self.giu_P[r] = BP[r, :2].copy()
                            self.b2c_ref = [float(arm[0]), float(arm[1])]
                        else:
                            for r in (0, 1):
                                self.giu_P[r] = self.b2c_P0[r] + s_ * (self.b2c_Pt[r] - self.b2c_P0[r])
                                self.giu_yaw[r] = wrap(self.b2c_y0[r] + s_ * wrap(self.b2c_yt[r] - self.b2c_y0[r]))
                            self.b2c_ref = [self.b2c_a0[r] + s_ * (self.b2c_at[r] - self.b2c_a0[r]) for r in (0, 1)]
                        eb = max(float(np.hypot(*(self.b2c_Pt[r] - BP[r, :2]))) for r in (0, 1))
                        ey = max(abs(wrap(self.b2c_yt[r] - yaw[r])) for r in (0, 1))
                        ea = max(abs(self.b2c_at[r] - arm[r]) for r in (0, 1))
                        if int(t * 10) % 10 == 0:
                            print(f"[B2C] t={t:.1f} s {s_:.2f} | con lech de {100 * eb:.1f} cm goc {np.degrees(ey):.1f} do arm {100 * ea:.1f} cm | "
                                  f"gan nguoi nhat {dmin_:.3f} m ({dten_}) | 2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                        if gan_ or (s_ >= 1.0 and eb < 0.01 and ey < 0.035 and ea < 0.01) or k > self.b2c_T + 6.0:
                            self.b2_g0, self.b2_s, s_rut = [g[0].copy(), g[1].copy()], 0.0, 0.0
                            self.xt_pha, self.xt_t0 = b2_sau(ph_, t), t
                            dau_ = nguoi_sang_the_gioi(0.0, 0.0); ps_r = np.radians(XT_YAW_NGUOI)
                            fw0_ = np.array([np.sin(ps_r), -np.cos(ps_r)]); le0_ = np.array([np.cos(ps_r), np.sin(ps_r)])
                            tt_ = " | ".join(f"R{r} de truoc {(BP[r, :2] - dau_) @ fw0_:+.3f} trai {(BP[r, :2] - dau_) @ le0_:+.3f} "
                                             f"goc {np.degrees(wrap(yaw[r] - ps_r)):+.1f} arm {arm[r]:.3f}" for r in (0, 1))
                            print(f"[B2C] t={t:.1f} XONG{' (DUNG: GAN NGUOI ' + dten_ + ')' if gan_ else (' (HET GIO)' if k > self.b2c_T + 6.0 else '')}: "
                                  f"lech de {100 * eb:.1f} cm goc {np.degrees(ey):.1f} do arm {100 * ea:.1f} cm | {tt_} | "
                                  f"kep R0 ({g[0][0]:.3f},{g[0][1]:.3f}) R1 ({g[1][0]:.3f},{g[1][1]:.3f}) 2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                            self.events.append("B2_CHUAN_XONG")
                    elif ph_ == "B2_DE":                    # 2 de tinh tien ve phia nguoi (-fw), arm giu, dung neu de gan nguoi < B2_DMIN
                        if k == 0.0 or not hasattr(self, "b2_P0") or getattr(self, "b2_P0_t", None) != self.xt_t0:
                            self.b2_P0 = [self.giu_P[0].copy(), self.giu_P[1].copy()]
                            self.b2_P0_t = self.xt_t0
                        f_ = min(B2_DE, B2_V * k)
                        dmin_, dten_ = 9.0, ""
                        for r in (0, 1):
                            for ten_p, pp_ in B2_NGUOI.items():
                                d_ = float(np.hypot(*(BP[r, :2] - np.array(pp_, dtype=float))))
                                if d_ < dmin_:
                                    dmin_, dten_ = d_, f"R{r}-{ten_p}"
                        gan_ = dmin_ < B2_DMIN
                        if not gan_:
                            for r in (0, 1):
                                self.giu_P[r] = self.b2_P0[r] - f_ * fw_
                        eb = max(float(np.hypot(*(self.giu_P[r] - BP[r, :2]))) for r in (0, 1))
                        if gan_ or (f_ >= B2_DE and eb < 0.01) or k > B2_DE / max(B2_V, 1e-3) + 6.0:
                            if gan_:
                                for r in (0, 1):
                                    self.giu_P[r] = BP[r, :2].copy()
                            mv_ = [float(np.hypot(*(BP[r, :2] - self.b2_P0[r]))) for r in (0, 1)]
                            self.b2_g0 = [g[0].copy(), g[1].copy()]
                            self.xt_pha, self.xt_t0 = b2_sau(ph_, t), t
                            print(f"[B2] t={t:.1f} DE xong: lui ({100 * mv_[0]:.1f},{100 * mv_[1]:.1f}) cm{' (DUNG: GAN NGUOI)' if gan_ else ''} | "
                                  f"gan nhat {dmin_:.3f} m ({dten_}) | de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) | "
                                  f"2 kep {np.hypot(*(g[0] - g[1])):.3f} m", flush=True)
                            self.events.append("B2_DE_XONG")
                            if B2_MOC_DE:
                                self.luu_moc(B2_MOC_DE)
                    elif ph_ == "B2_HA" and B2_HA_KEP_Z > 0:     # ha TUNG robot toi kep z = B2_HA_KEP_Z
                        if getattr(self, "b2_zc_t", None) != self.xt_t0:
                            self.b2_zc_t = self.xt_t0
                            self.b2_ha_r = [max(0.0, float(zc[r]) - B2_HA_KEP_Z) for r in (0, 1)]
                            print(f"[B2] t={t:.1f} HA theo kep: kep z ({zc[0]:.3f},{zc[1]:.3f}) -> {B2_HA_KEP_Z:.3f} | ha ({100 * self.b2_ha_r[0]:.1f},{100 * self.b2_ha_r[1]:.1f}) cm", flush=True)
                        hr_ = [min(self.b2_ha_r[r], XT_V * k) for r in (0, 1)]
                        lt = [self.b2_lt[r] - hr_[r] for r in (0, 1)]
                        if (all(hr_[r] >= self.b2_ha_r[r] for r in (0, 1)) and all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1))) \
                                or k > max(self.b2_ha_r) / max(XT_V, 1e-3) + 6.0:
                            self.b2_lt = lt
                            self.xt_pha, self.xt_t0 = b2_sau(ph_, t), t
                            print(f"[B2] t={t:.1f} HA xong: lift ({lift[0]:.3f},{lift[1]:.3f}) kep z ({zc[0]:.3f},{zc[1]:.3f})", flush=True)
                            self.events.append(f"{ph_}_XONG")
                    elif ph_ == "B2_HA" and B2_GO:          # ha nhu thuong + phat hien kep bi chan
                        if getattr(self, "b2h_t", None) != self.xt_t0:
                            self.b2h_t = self.xt_t0
                            self.b2h_l0 = [float(x) for x in self.b2_lt]
                            self.b2h_z0 = [float(zc[r]) for r in (0, 1)]
                            if not hasattr(self, "b2_thu"):
                                self.b2_thu = 0
                            print(f"[B2G] t={t:.1f} HA bat dau (lan {self.b2_thu + 1}): lift ({lift[0]:.3f},{lift[1]:.3f}) kep z ({zc[0]:.3f},{zc[1]:.3f})", flush=True)
                        h = min(B2_HA, XT_V * k)
                        lt = [self.b2_lt[r] - h for r in (0, 1)]
                        dl_ = [self.b2h_l0[r] - lift[r] for r in (0, 1)]
                        dzk_ = [self.b2h_z0[r] - zc[r] for r in (0, 1)]
                        chan_ = [r for r in (0, 1) if dl_[r] > 0.04 and dl_[r] - dzk_[r] > B2_CHAN]
                        if int(t * 10) % 10 == 0:
                            print(f"[B2G] t={t:.1f} HA: lift da ha ({100 * dl_[0]:.1f},{100 * dl_[1]:.1f}) cm, kep da ha ({100 * dzk_[0]:.1f},{100 * dzk_[1]:.1f}) cm", flush=True)
                        if chan_ and self.b2_thu < B2_THU_MAX:
                            self.b2_thu += 1
                            self.b2g_r = chan_
                            ten_tay = {0: ("co tay T", "ngon T"), 1: ("co tay P", "ngon P")}
                            self.b2g_v = {}
                            for r in chan_:
                                a_, b_ = (np.array(B2_NGUOI[n_][:2], dtype=float) for n_ in ten_tay[r])
                                ab_ = b_ - a_; u_ = float(np.clip((g[r] - a_) @ ab_ / max(ab_ @ ab_, 1e-9), 0, 1))
                                v_ = g[r] - (a_ + u_ * ab_); d_ = float(np.hypot(*v_))
                                hw_ = v_ / d_ if d_ > 1e-3 else fw_
                                self.b2g_v[r] = hw_ * max(0.02, B2_CACH - d_)
                                print(f"[B2G] t={t:.1f} KEP R{r} BI CHAN: lift ha {100 * dl_[r]:.1f} cm ma kep chi ha {100 * dzk_[r]:.1f} cm | "
                                      f"kep cach ban tay uoc luong {100 * d_:.1f} cm -> dich kep {100 * np.hypot(*self.b2g_v[r]):.1f} cm "
                                      f"huong ({hw_[0]:+.2f},{hw_[1]:+.2f}) (lan {self.b2_thu}/{B2_THU_MAX})", flush=True)
                            self.events.append("B2_KEP_BI_CHAN")
                            self.xt_pha, self.xt_t0 = "B2_GO", t
                            self.b2g_buoc = "NANG"
                        elif (h >= B2_HA and all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1))) or k > B2_HA / max(XT_V, 1e-3) + 6.0:
                            self.b2_lt = lt
                            self.xt_pha, self.xt_t0 = b2_sau(ph_, t), t
                            print(f"[B2] t={t:.1f} HA xong: lift ({lift[0]:.3f},{lift[1]:.3f}) kep z ({zc[0]:.3f},{zc[1]:.3f})"
                                  f"{' (VAN BI CHAN R' + str(chan_) + ', het lan thu)' if chan_ else ''}", flush=True)
                            self.events.append(f"{ph_}_XONG")
                    elif ph_ == "B2_GO":                    # go kep bi chan: nang lai -> dich kep ra xa ban tay -> ha lai
                        lt = list(self.b2h_l0)
                        if self.b2g_buoc == "NANG":
                            if all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1)) or k > 8.0:
                                self.b2g_buoc, self.b2g_t = "DICH", t
                                self.b2g_g0 = {r: self.b2_g0[r].copy() for r in self.b2g_r}
                                print(f"[B2G] t={t:.1f} da nang lai: lift ({lift[0]:.3f},{lift[1]:.3f}) kep z ({zc[0]:.3f},{zc[1]:.3f}) -> dich kep", flush=True)
                        elif self.b2g_buoc == "DICH":
                            kk_ = t - self.b2g_t
                            xong_ = True
                            for r in self.b2g_r:
                                n_ = float(np.hypot(*self.b2g_v[r]))
                                f_ = min(1.0, kk_ * B2_V / max(n_, 1e-6))
                                self.b2_g0[r] = self.b2g_g0[r] + f_ * self.b2g_v[r]
                                xong_ = xong_ and f_ >= 1.0 and float(np.hypot(*(self.b2_g0[r] - g[r]))) < 0.01
                            if xong_ or kk_ > 8.0:
                                print(f"[B2G] t={t:.1f} dich kep xong: " + " ".join(
                                    f"R{r} lech {100 * np.hypot(*(self.b2_g0[r] - g[r])):.1f} cm" for r in self.b2g_r) + " -> HA lai", flush=True)
                                self.b2_lt = list(self.b2h_l0)
                                self.xt_pha, self.xt_t0 = "B2_HA", t
                    elif ph_ in ("B2_NANG2", "B2_HA"):
                        dz_ = B2_NANG2 if ph_ == "B2_NANG2" else -B2_HA
                        h = min(abs(dz_), XT_V * k)
                        lt = [self.b2_lt[r] + np.sign(dz_) * h for r in (0, 1)]
                        if ph_ == "B2_NANG2" and any(B2_NANG2_R):       # 30/11: nang THEM rieng tung kep (vd R1 +4 cm: mep ao phia tay phai cao hon co tay)
                            lt = [lt[r] + min(float(B2_NANG2_R[r]), XT_V * k) for r in (0, 1)]
                        if (h >= abs(dz_) and all(abs(lt[r] - lift[r]) < LIFT_TOL for r in (0, 1))) or k > (abs(dz_) + max(B2_NANG2_R)) / max(XT_V, 1e-3) + 6.0:
                            self.b2_lt = lt
                            self.xt_pha, self.xt_t0 = b2_sau(ph_, t), t
                            print(f"[B2] t={t:.1f} {ph_[3:]} xong: lift ({lift[0]:.3f},{lift[1]:.3f}) kep z ({zc[0]:.3f},{zc[1]:.3f})", flush=True)
                            self.events.append(f"{ph_}_XONG")
                    elif ph_ == "B2_GIU" and k >= B2_GIU:
                        self.xt_pha = "B2_XONG"
                    self.b2_s = s_rut
                    for r in (0, 1):                          # kep r -> b2_g0 - s_rut * fw_: arm theo huong tay, xoay than tai cho cho phan ngang
                        if self.xt_pha == "B2_DE":
                            a[r, 4] = 0.0                     # luc de di: arm + goc than giu nguyen
                            continue
                        if self.xt_pha == "B2_CHUAN":         # arm theo duong noi suy toi arm chuan (goc than do B2_CHUAN dat)
                            ref_ = getattr(self, "b2c_ref", None)   # buoc dau B2_CHUAN chua co ref -> arm dung yen 1 buoc
                            a[r, 4] = 0.0 if ref_ is None else float(np.clip(cmd(ref_[r] - arm[r], RATE["arm"], 3.0), -0.3, 0.3))
                            continue
                        e_ = self.b2_g0[r] - s_rut * fw_ - g[r]
                        u_ = np.array([np.cos(yaw[r]), np.sin(yaw[r])])
                        n_ = np.array([-u_[1], u_[0]])
                        ea_ = float(e_ @ u_)
                        if arm[r] <= B2_ARM_MIN and ea_ < 0:
                            ea_ = 0.0
                        a[r, 4] = float(np.clip(cmd(ea_, RATE["arm"], 3.0), -0.3, 0.3))
                        rr_ = max(float(np.hypot(*(g[r] - BP[r, :2]))), 0.3)
                        self.giu_yaw[r] = wrap(self.giu_yaw[r] + float(np.clip(1.0 * float(e_ @ n_) / rr_, -0.3, 0.3)) * dtb)
                    if self.xt_pha == "B2_XONG":
                        ds_ = []
                        for im_ in (rgb[1], rgb[2], rgb[3], rgb[4]):    # diem DEN (soc ao nguoi): co tay R0, R1, dau R0, R1
                            im_ = np.asarray(im_)[..., :3].astype(np.int16)
                            mx_, mn_ = im_.max(-1), im_.min(-1)
                            m_ = (mx_ < 75) & (mx_ - mn_ < 25)
                            cs_ = np.nonzero(m_)[1]
                            ds_.append((int(m_.sum()), int(np.median(cs_)) if len(cs_) else -1))
                        print(f"[B2] t={t:.1f} XONG: diem den (so, cot giua) co tay R0 {ds_[0]} R1 {ds_[1]} | dau R0 {ds_[2]} R1 {ds_[3]} | "
                              f"kep z ({zc[0]:.3f},{zc[1]:.3f}) 2 kep {np.hypot(*(g[0] - g[1])):.3f} m | arm ({arm[0]:.3f},{arm[1]:.3f}) "
                              f"de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f})", flush=True)
                        self.events.append("B2_XONG")
                        if B2_MOC:
                            self.luu_moc(B2_MOC)
                        self.xt_pha = "B2_DUNG"
                for r in (0, 1):
                    a[r, 3] = cmd(lt[r] - lift[r], RATE["lift"], 3.0)
                if self.xt_pha == "B5_HA":
                    a[0, 3] = -1.0                                      # B5: R0 ha NHANH het toc do
                if int(t * 20) % 20 == 0:
                    print(f"[MAC] t={t:.1f} {self.xt_pha} | arm ({arm[0]:.3f},{arm[1]:.3f}) | giua 2 kep ({gm[0]:.3f},{gm[1]:.3f}) z ({zc[0]:.3f},{zc[1]:.3f}) | "
                          f"lift ({lift[0]:.3f},{lift[1]:.3f}) dich ({lt[0]:.3f},{lt[1]:.3f}) | 2 kep {np.hypot(*(g[0] - g[1])):.3f} m | "
                          f"de0 ({BP[0,0]:.2f},{BP[0,1]:.2f}) de1 ({BP[1,0]:.2f},{BP[1,1]:.2f}) yaw ({np.degrees(yaw[0]):.0f},{np.degrees(yaw[1]):.0f})", flush=True)

            elif self.mode == "RELEASE":    # tha robot_1 truoc, roi robot_0 ha thap va tha
                k = t - self.t_mode
                if k < 0.2:
                    a[1, 8] = -1.0
                a[1, 3] = cmd(0.30 - lift[1], RATE["lift"], 3.0)
                a[0, 3] = cmd((0.95 if k < 3 else 0.15) - lift[0], RATE["lift"], 3.0)
                if 6.0 < k < 6.2:
                    a[0, 8] = -1.0
                if k > 8:
                    self.set_mode("DONE", t)

            self.cap_nhat_giai_doan(t)
            tags = self.events + A0.events + A1.events
            self.events, A0.events, A1.events = [], [], []
            if not tags and t - self.snap_t >= SNAP_EVERY:
                tags = [f"dinh_ky_{self.mode}_r0-{A0.s}_r1-{A1.s}"]
            if tags:
                self.snap_t = t
                self.snap(t, rgb, tags, hd)

            if SNAP and VID_FPS > 0 and t - self.vid_t >= 1.0 / VID_FPS - 1e-6:
                self.vid_t = t
                self.video(t, rgb, A0, A1)

            if int(t * 20) % 20 == 0:
                print(f"[DBG] t={t:.1f} {self.mode}{'/' + KF[self.ki][0] if self.mode == 'DRESS' else ''} | "
                      f"r0={A0.s} xy=({BP[0,0]:.2f},{BP[0,1]:.2f}) lift={lift[0]:.2f} arm={arm[0]:.2f} kep={float(JP[0,11]):.3f} ngon_z={A0.ftz if A0.ftz is not None else -1:.3f} vai={cloth[0]} gau={hem[0]} | "
                      f"r1={A1.s} xy=({BP[1,0]:.2f},{BP[1,1]:.2f}) lift={lift[1]:.2f} arm={arm[1]:.2f} kep={float(JP[1,11]):.3f} ngon_z={A1.ftz if A1.ftz is not None else -1:.3f} vai={cloth[1]} gau={hem[1]}", flush=True)
            # 08/11 seed 43/44: R0 (SCAN / NAV) chay ve +x DAM VAO R1 (R1 theo sau R0 cham hon, 2 robot trung cho, camera dau R1 den).
            # Khi R1 chua tu di (SCAN hoac R1 IDLE/LOST): R0 chay ve phia R1 thi giam toc theo khoang cach, gan qua thi dung cho R1 tranh.
            if self.mode == "SCAN" or (self.mode == "GRASP" and A1.s in ("IDLE", "LOST")):
                gap = float(BP[1, 0] - BP[0, 0])
                cy, sy = float(np.cos(yaw[0])), float(np.sin(yaw[0]))
                vx0 = a[0, 0] * cy - a[0, 1] * sy          # van toc the gioi theo x cua lenh R0
                if vx0 > 0 and gap < CACH_R1 + 0.15:
                    k = float(np.clip((gap - CACH_R1) / 0.15, 0.0, 1.0))
                    a[0, 0] *= k
                    a[0, 1] *= k
                    if t - getattr(self, "cach_t", -9) > 1.0:
                        self.cach_t = t
                        print(f"[R0] GAN R1 (cach {gap:.2f} m) -> giam toc x{k:.2f} cho R1 tranh", flush=True)
            for r_ in self.nga_r:
                a[r_, :] = 0.0              # robot da nghieng: dung han, khong dong/mo kep
            return a
    return Policy()
