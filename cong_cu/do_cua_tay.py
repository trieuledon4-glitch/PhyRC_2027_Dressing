import sys, json, glob, numpy as np
sys.path.insert(0, 'cong_cu'); import kiem_tay_khe as K
P0, T, lab, hem, loops = K.luoi(); cuffs = K.cua_tay(P0, loops) if hasattr(K,'cua_tay') else None
if cuffs is None:
    od = sorted(loops, key=lambda L: P0[L, 0].mean()); cuffs = [od[0], od[-1]]
for slot, rj in zip(sys.argv[1::2], sys.argv[2::2]):
    X = np.load(slot)['g0_pos'].astype(float); arms = json.load(open(rj))['metadata']['arms_world_m']
    print('==', slot)
    for ten in ('left', 'right'):
        sh, el, wr, tp = [np.array(q) for q in arms[ten]]
        k = K.do_cua(X, arms[ten], cuffs)
        s = ' | '.join(f"cua{ci} tam ({X[cf].mean(0)[0]:+.2f},{X[cf].mean(0)[1]:+.2f},{X[cf].mean(0)[2]:.2f}) cach dau ngon {100*np.linalg.norm(X[cf].mean(0)-tp):.0f} cm, cach vai {100*np.linalg.norm(X[cf].mean(0)-sh):.0f} cm" for ci, cf in enumerate(cuffs))
        print(f"  {ten}: {K.mo_ta_cua(k)}\n     {s}\n     dau ngon ({tp[0]:+.2f},{tp[1]:+.2f},{tp[2]:.2f}) vai ({sh[0]:+.2f},{sh[1]:+.2f},{sh[2]:.2f})")
