import sys, json, numpy as np
sys.path.insert(0,'cong_cu'); import kiem_tay_khe as K
P0,T,lab,hem,loops=K.luoi(); od=sorted(loops,key=lambda L:P0[L,0].mean()); cuffs={'left':od[0],'right':od[-1]}
d=np.load('teleop_ban/teleop_gon.npz'); gt=d['g0_t']; G=d['g0_positions']
arms=json.load(open('teleop_ban/eval/20261123T080043_232212Z_8ce6c4/result.json'))['metadata']['arms_world_m']
for T in [24,28,30,33,37,39,40,41,42,44,46,48,50,52,53.5,55,57]:
    j=int(np.argmin(abs(gt-T))); X=G[j].astype(float); s=[]
    for h in ('left','right'):
        sh,el,wr,tp=[np.array(q) for q in arms[h]]
        u=(el-tp)/np.linalg.norm(el-tp); up=np.array([0,0,1.])-u[2]*u; up/=np.linalg.norm(up); lat=np.cross(u,up)
        R=X[cuffs[h]]; c=R.mean(0); w,v=np.linalg.eigh(np.cov((R-c).T)); n=v[:,0]; rel=c-tp
        k=K.do_cua(X,arms[h],[cuffs[h]])
        hm=X[hem]; hd=(hm-tp)@u; lt=np.linalg.norm((hm-tp)-np.outer(hd,u),axis=1); near=lt<0.15
        s.append(f"{h[0].upper()}: cua doc{100*rel@u:+4.0f} len{100*rel@up:+4.0f} ngang{100*rel@lat:+4.0f} |n.u|{abs(n@u):.2f} {'QUA@%.0f'%(100*k['s']) if k['trong'] else 'chua'} gau{100*np.median(hd[near]) if near.any() else float('nan'):+4.0f}")
    print(f"t {gt[j]:5.1f} | "+" | ".join(s))
