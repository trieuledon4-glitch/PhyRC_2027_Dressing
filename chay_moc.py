#!/usr/bin/env python3
"""Chay policy CO DIEM LUU (chi dung khi phat trien; bai nop van chay tu dau bang evaluate_policy.py).

Giong scripts/evaluate_policy.py (1 seed), them 2 viec:
  1. LUU: khi policy dat `policy.moc_can = "<ten_moc>"` (json "luu_moc": true), luu
       - trang thai mo phong (hat ao, tu the robot, kep dang giu hat nao) bang save_state_slot cua moi truong
         -> <luu_dir>/slot_<ten_moc>.npz
       - trang thai ben trong policy (giai doan, bien dang dung) -> <luu_dir>/<ten_moc>_policy.pkl
       - thong tin (thoi gian, seed, json) -> <luu_dir>/<ten_moc>.json
  2. NAP (--tu-moc <ten_moc>): tao moi truong tu slot (DressingEnv(initial_slot=...)), tao policy moi tu json,
     do lai bien ben trong da luu, cong them do lech thoi gian de policy thay dong ho chay tiep tu luc luu.

Chay trong container (qua ./run.sh python /project/chay_moc.py ...); xem chay_tu_moc.sh.
Khong sua code ban to chuc: chi goi DressingEnv / EvaluationSession / save_state_slot co san.
"""
import argparse
import importlib.util
import json
import pickle
from pathlib import Path
import sys
import time

ROOT = Path('/project') if Path('/project/src/PhyRC_Sim').is_dir() else Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'src/PhyRC_Sim'))
sys.path.insert(0, str(ROOT / 'scripts'))

# bien policy KHONG nap lai (anh/video lan moi ghi vao thu muc moi, bat dau tu khung 1)
KHONG_NAP = {"dir", "vn", "vinfo", "vid_t", "snap_t", "events", "moc_can", "hat_can", "dung_ngoai", "co_do", "co_dung", "r_dinh", "cua_ra"}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--policy', type=Path, required=True)
    ap.add_argument('--checkpoint', type=Path, required=True)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--seconds', type=float, required=True)
    ap.add_argument('--luu-dir', type=Path, required=True, help='thu muc diem luu, vd /output/states_toi/seed42')
    ap.add_argument('--tu-moc', default=None, help='ten moc de nap (bo trong = chay tu dau)')
    ap.add_argument('--luu-moi', type=Path, default=None,
                    help='khi chay TU MOC: van luu moc moi (vd moc_mo_khe_xong) vao thu muc nay (khong ghi de moc goc)')
    ap.add_argument('--output', type=Path, default=Path('/output/evaluation/moc'))
    ap.add_argument('--tay-json', type=Path, default=None,
                    help='khung tay nguoi (arms_world_m) -> moi lan luu: kiem tay/mep gau (cong_cu/kiem_tay_khe.py), dat policy.dung_ngoai khi can dung')
    ap.add_argument('--co-ngang', type=float, default=0.08, help='B5: lo co coi la TREN dau khi lech ngang < (m) va cao hon dinh dau')
    ap.add_argument('--co-dung', type=float, default=0.01, help='B5: lo co di < (m) sau 2 lan kiem -> ao khong theo robot, dung')
    ap.add_argument('--nap-buoc', type=int, default=10, help='so buoc dung yen sau khi nap moc (dat dich = vi tri da luu)')
    ap.add_argument('--dung-cua', action='store_true', help='kiem tay: CHI dung khi ca 2 ban tay ra khoi cua tay ao')
    ap.add_argument('--gau-vai', type=float, default=0.08, help='dung khi mep gau CA 2 tay cach vai < gia tri nay (m)')
    args = ap.parse_args()

    from policy_cli import install_failure_handler
    install_failure_handler()
    import numpy as np
    from Policy.environment import DressingEnv
    from Policy.evaluation_live import EvaluationSession

    slot = None
    if args.tu_moc:
        slot = args.luu_dir / f'slot_{args.tu_moc}.npz'
        meta = json.loads((args.luu_dir / f'{args.tu_moc}.json').read_text())
        if int(meta['seed']) != args.seed:
            raise SystemExit(f'[MOC] moc {args.tu_moc} luu voi seed {meta["seed"]}, khong phai {args.seed}')
        print(f'[MOC] nap {slot} (luu luc t={meta["t"]:.1f} s, json {meta["checkpoint"]})', flush=True)
    t_wall0 = time.time()
    env = DressingEnv(profile='actor_rgbd', max_episode_steps=round(args.seconds * 20), initial_slot=slot)
    session = EvaluationSession.for_policy(env, args.output / 'episodes')

    spec = importlib.util.spec_from_file_location('phyrc_submitted_policy', args.policy)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module            # de pickle tim duoc lop Arm cua policy
    spec.loader.exec_module(module)
    policy = module.load_policy(checkpoint=args.checkpoint, observation_space=env.observation_space,
                                action_space=env.action_space)

    obs, info = env.reset(seed=args.seed)
    if hasattr(policy, 'reset'):
        policy.reset()
    if args.tu_moc:                             # 12/11: NAP MOC CHO DUNG - dich dieu khien (state lift/arm/co tay) = vi tri khop DA LUU
        z_ = np.load(slot)                      # (moi truong luu ca dich lenh lan vi tri that; lech nhau -> nap xong PD keo arm ve dich cu)
        def _khop(rig, jp):
            return dict(lift=float(jp[rig['lift_idx']]), arm=float(np.sum(jp[list(rig['arm_joint_idx'])])),
                        yaw=float(jp[rig['yaw_idx']]), pitch=float(jp[rig['pitch_idx']]), roll=float(jp[rig['roll_idx']]))
        luu_ = []
        for r_, rig in enumerate(env.rigs):
            jp_ = np.asarray(z_[f'r{r_}_jpos'], dtype=float)
            k_ = _khop(rig, jp_)
            luu_.append(k_)
            cu_ = {a_: float(rig['state'][a_]) for a_ in k_}
            for a_, v_ in k_.items():
                rig['state'][a_] = v_
            print(f'[NAP] R{r_} dich lenh cu ' + ' '.join(f'{a_} {cu_[a_]:.3f}' for a_ in k_) +
                  ' -> dat = vi tri da luu ' + ' '.join(f'{a_} {v_:.3f}' for a_, v_ in k_.items()), flush=True)
        a0_ = np.zeros(env.action_space.shape, dtype=np.float32)
        for _ in range(args.nap_buoc):           # dung yen cho khop on dinh
            obs, _r, _te, _tr, info = env.step(a0_)
        for r_, rig in enumerate(env.rigs):
            jp_ = M_jp = env.M._to_np(rig['robot'].get_joint_positions()).reshape(-1).astype(float)
            k_ = _khop(rig, jp_)
            lech_ = {a_: k_[a_] - luu_[r_][a_] for a_ in k_}
            lmax_ = max(abs(v_) for a_, v_ in lech_.items() if a_ in ('lift', 'arm'))
            print(f'[NAP] R{r_} sau {args.nap_buoc} buoc: ' + ' '.join(f'{a_} {k_[a_]:.3f} (lech {100 * lech_[a_]:+.1f} cm)' if a_ in ('lift', 'arm')
                  else f'{a_} {k_[a_]:.3f} (lech {lech_[a_]:+.3f} rad)' for a_ in k_) + (' -> LECH > 1 cm!' if lmax_ > 0.01 else ' -> OK'), flush=True)
    t_lech = 0.0
    if args.tu_moc:
        with open(args.luu_dir / f'{args.tu_moc}_policy.pkl', 'rb') as f:
            d = pickle.load(f)
        for k, v in d.items():
            if k not in KHONG_NAP:
                setattr(policy, k, v)
        policy.vao_lai = True                   # policy bat dau lai buoc dang lam (dung tham so json moi)
        t_now = float(np.asarray(obs['simulation_time_s']).ravel()[0])
        t_lech = float(meta['t']) - t_now
        print(f'[MOC] da nap {len(d)} bien policy: mode={getattr(policy, "mode", None)} giai_doan={getattr(policy, "giai_doan", None)} '
              f'mb={getattr(policy, "mb", None)}; dong ho policy cong them {t_lech:.2f} s', flush=True)
    session.start({'mode': 'policy_moc', 'seed': args.seed, 'tu_moc': args.tu_moc,
                   'human_spawn': info['human_spawn'], 'garment_spawn': info['garment_spawn'],
                   'source_sha256': info['source_sha256'], 'source_commit': info['source_commit']})
    print(f'[MOC] khoi dong xong sau {time.time() - t_wall0:.0f} s thuc', flush=True)

    def sua_gio(o):
        if t_lech == 0.0:
            return o
        o = dict(o)
        o['simulation_time_s'] = np.asarray(o['simulation_time_s'], dtype=np.float64) + t_lech
        return o

    elapsed, t_vong0 = 0.0, time.time()
    kiem = None
    if args.tay_json and args.tay_json.exists():            # CHI KHI PHAT TRIEN: kiem tay giua 2 lop + mep gau sau moi lan luu
        sys.path.insert(0, str(ROOT / 'cong_cu'))
        import kiem_tay_khe as KT
        _P0, _T, _lab, _hem, _ = KT.luoi()
        _arms = json.loads(args.tay_json.read_text())
        _ra = {'left': 0, 'right': 0}
        _cuffs = KT.cua_tay_ao(_P0, KT.luoi()[4])
        _co = KT.lo_co(_P0, KT.luoi()[4]) if 'neck_chain' in _arms else None
        _co_ls = []                                          # lich su tam lo co (de biet ao co theo robot khong)

        def kiem_co(ten_m, X):
            """CHI KHI PHAT TRIEN (B5): tam lo co ao so voi dinh dau -> policy.co_do; ao khong theo robot -> policy.co_dung."""
            k = KT.do_co(X, _co, _arms['neck_chain'])
            dinh = np.array(_arms['neck_chain'][-1][:2], float)
            k['ve_dau'] = (dinh - k['tam'][:2]).tolist()       # vecto ngang (the gioi) dua lo co ve dau
            # lo co TREN dau (lech ngang < co_ngang, cao hon dinh dau) HOAC da ra SAU dau (truoc < 0, lech trai/phai < co_ngang)
            k['tren'] = bool((k['ngang'] < args.co_ngang and k['cao'] > 0) or (k['truoc'] < 0 and abs(k['trai']) < args.co_ngang))
            k['ten'] = ten_m
            _co_ls.append(k['tam'].copy())
            di = None
            if len(_co_ls) >= 3:
                di = float(np.linalg.norm(_co_ls[-1] - _co_ls[-3]))
            print(f"[CO] {ten_m}: {KT.mo_ta_co(k)}{'' if di is None else f' | lo co di {100 * di:.1f} cm / 2 lan kiem'}"
                  f"{' -> TREN DAU' if k['tren'] else ''}", flush=True)
            k['tam'] = k['tam'].tolist()
            k['vanh'] = X[_co].tolist()                       # cac diem vanh lo co (de R1 chon cho kep)
            policy.co_do = k
            if di is not None and di < args.co_dung and not k['tren'] and not ten_m.endswith('_00'):
                policy.co_dung = f'AO KHONG THEO ROBOT (lo co chi di {100 * di:.1f} cm sau 2 lan kiem)'
                print(f'[CO] DUNG: {policy.co_dung}', flush=True)

        def kiem(ten_m, X):
            kq = {h: KT.doc_tay(X, _arms[h], _lab, _hem) for h in ('left', 'right')}
            dong = []
            for h in ('left', 'right'):
                k = kq[h]
                _ra[h] = 0 if k['giua'] else _ra[h] + 1
                vai = None if k['s_gau'] is None else k['s_vai'] - k['s_gau']
                kq[h]['vai'] = vai
                dong.append(f"{'TRAI' if h == 'left' else 'PHAI'} {k['kb']}/{k['kc']} gau "
                            + ('xa' if vai is None else f"+{100 * k['s_gau']:.0f} cm, cach khuyu {100 * (k['s_khuyu'] - k['s_gau']):+.0f}, "
                               f"cach vai {100 * vai:+.0f}"))
            print(f'[KIEM] {ten_m}: ' + ' | '.join(dong), flush=True)
            cua_ = {h: KT.do_cua(X, _arms[h], _cuffs) for h in ('left', 'right')}      # 12/11: tay qua cua tay ao chua
            print(f'[CUA] {ten_m}: ' + ' | '.join(f"{'TRAI' if h == 'left' else 'PHAI'} {KT.mo_ta_cua(cua_[h])}" for h in ('left', 'right')), flush=True)
            policy.cua_ra = all(cua_[h]['ra'] for h in ('left', 'right'))   # CHI KHI PHAT TRIEN: policy B5_QD cho dieu nay moi ha
            if args.dung_cua:                   # chi dung khi CA 2 ban tay da ra khoi cua tay ao (bo cac luat gau/khe)
                if all(cua_[h]['ra'] for h in ('left', 'right')):
                    return 'CA 2 BAN TAY DA RA KHOI CUA TAY AO'
                return None
            if all(kq[h]['vai'] is not None and kq[h]['vai'] < args.gau_vai for h in ('left', 'right')):
                return f'GAU TOI GAN VAI (< {100 * args.gau_vai:.0f} cm ca 2 tay)'
            for h in ('left', 'right'):
                if _ra[h] >= 2:
                    return f"TAY {'TRAI' if h == 'left' else 'PHAI'} RA KHOI KHE (2 lan kiem lien tiep)"
            return None
    args.luu_dir.mkdir(parents=True, exist_ok=True)
    while True:
        started = time.perf_counter()
        policy.r_dinh = [rg['state'].get('grabbed') is not None for rg in env.rigs]   # CHI KHI PHAT TRIEN: kep nao dang dinh ao
        o = sua_gio(obs)
        action = np.asarray(policy(o), dtype=np.float32)
        elapsed += time.perf_counter() - started + 0.05
        ten = getattr(policy, 'moc_can', None)
        if ten and (not args.tu_moc or args.luu_moi):   # chay tu dau, hoac chay tu moc co --luu-moi
            policy.moc_can = None
            t_pol = float(np.asarray(o['simulation_time_s']).ravel()[0])
            ldir = args.luu_moi or args.luu_dir
            ldir.mkdir(parents=True, exist_ok=True)
            M = env.M
            cu = M.STATE_DIR
            try:
                M.STATE_DIR = str(ldir)
                ok = M.save_state_slot(ten, env.cloths, env.rigs)
            finally:
                M.STATE_DIR = cu
            d = {k: v for k, v in policy.__dict__.items() if k not in KHONG_NAP}
            with open(ldir / f'{ten}_policy.pkl', 'wb') as f:
                pickle.dump(d, f)
            (ldir / f'{ten}.json').write_text(json.dumps({
                'ten': ten, 't': t_pol, 'seed': args.seed, 'checkpoint': str(args.checkpoint),
                'policy': str(args.policy), 'nap_tu': args.tu_moc,
                'giay_thuc_tu_dau': round(time.time() - t_wall0 + (float(meta.get('giay_thuc_tu_dau', 0)) if args.tu_moc else 0.0), 1),
                'luu_luc': time.strftime('%Y-%m-%d %H:%M:%S')}, indent=1))
            print(f'[MOC] LUU {ten} t={t_pol:.1f} ok={ok} -> {ldir} (sau {time.time() - t_wall0:.0f} s thuc)', flush=True)
        elif ten:
            print(f'[MOC] (dang chay tu moc) bo qua luu {ten}', flush=True)
            policy.moc_can = None
        hat = getattr(policy, 'hat_can', None)          # chi luu VI TRI HAT AO (nhanh) -> slot_<ten>.npz chi co g0_pos
        if hat and (not args.tu_moc or args.luu_moi):
            policy.hat_can = None
            ldir = args.luu_moi or args.luu_dir
            ldir.mkdir(parents=True, exist_ok=True)
            Xh = env.M._to_np(env.cloths[0].get_world_positions())[0].astype(np.float32)
            np.savez(ldir / f'slot_{hat}.npz', g0_pos=Xh)
            print(f'[MOC] LUU HAT {hat} -> {ldir}', flush=True)
            ten = ten or hat
        elif hat:
            policy.hat_can = None
        if ten and kiem is not None:
            try:
                Xk = env.M._to_np(env.cloths[0].get_world_positions())[0].astype(float)
                ly = kiem(ten, Xk)
                if ly:
                    policy.dung_ngoai = ly
                    print(f'[KIEM] DUNG: {ly}', flush=True)
            except Exception as e:
                print(f'[KIEM] loi: {e}', flush=True)
            if _co is not None and str(getattr(policy, 'xt_pha', '')).startswith('B5_'):
                try:
                    kiem_co(ten, Xk)
                except Exception as e:
                    print(f'[CO] loi: {e}', flush=True)
        obs, _, terminated, truncated, info = env.step(action)
        clk = getattr(session, 'clock', None)        # chi de chan doan: bao policy chup anh luc ao VUA CHAM NGUOI
        if clk is not None and clk.first_contact_tick is not None and not getattr(main, 'da_cham', False):
            main.da_cham = True
            t_c = float(np.asarray(sua_gio(obs)['simulation_time_s']).ravel()[0])
            print(f'[MOC] AO CHAM NGUOI lan dau t={t_c:.2f}', flush=True)
            if hasattr(policy, 'events'):
                policy.events.append('MAC_CHAM_NGUOI')
        if not session.active:
            raise RuntimeError(f'Evaluation measurement failed: {session.last_report}')
        if terminated or truncated or elapsed >= args.seconds:
            break
    session.finish(reason='policy_horizon')
    print(f'[MOC] XONG: {elapsed:.1f} s mo phong, {time.time() - t_vong0:.0f} s thuc cho vong chay, '
          f'{time.time() - t_wall0:.0f} s thuc tong', flush=True)
    env.close()


if __name__ == '__main__':
    main()
