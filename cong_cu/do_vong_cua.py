import sys, json, numpy as np
sys.path.insert(0, 'cong_cu'); import kiem_tay_khe as K
P0, T, lab, hem, loops = K.luoi()
od = sorted(loops, key=lambda L: P0[L, 0].mean()); cf = od[-1]
arms = json.load(open(sys.argv[1]))['metadata']['arms_world_m']
sh, el, wr, tp = [np.array(q) for q in arms['right']]
u = (el-tp)/np.linalg.norm(el-tp); up = np.array([0,0,1.])-u[2]*u; up/=np.linalg.norm(up); lat=np.cross(u,up)
for sp in sys.argv[2:]:
    R = np.load(sp)['g0_pos'].astype(float)[cf]; c = R.mean(0)
    w, v = np.linalg.eigh(np.cov((R-c).T)); n = v[:,0]; r = np.linalg.norm(R-c,axis=1).mean()
    rel = c - tp
    # where axis line hits ring plane
    den = u@n; s = ((c-tp)@n)/den if abs(den)>1e-6 else np.nan; q = tp + s*u
    print(f"{sp.split('_')[-2:]}: tam (doc {100*rel@u:+.0f}, len {100*rel@up:+.0f}, ngang {100*rel@lat:+.0f}) cm | r {100*r:.0f} cm | ring plane normal.u {abs(den):.2f} | truc tay cat mat phang o doc {100*s:+.0f} cm, cach tam {100*np.linalg.norm(q-c):.0f} cm (can < {115*r:.0f})")
