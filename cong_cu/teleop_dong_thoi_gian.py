import numpy as np, json
d=np.load('teleop_ban/teleop_gon.npz'); t=d['t']
arms=json.load(open('teleop_ban/eval/20261123T080043_232212Z_8ce6c4/result.json'))['metadata']['arms_world_m']
H={h:[np.array(p) for p in arms[h]] for h in arms}  # sh, el, wr, tip
def st(r,i):
    L=d[f'{r}_links'][i]; J=d[f'{r}_joint_positions'][i]; q=L[0,3:]
    yaw=np.degrees(2*np.arctan2(q[2],q[3]))
    g=(L[49,:3]+L[51,:3])/2
    return L[0,:2],yaw,J[3],J[4:8].sum(),J[8:11],J[11],g,bool(d[f'{r}_attachment_present'][i])
for T in list(range(0,25,3))+list(range(25,62,1))+list(range(62,86,4)):
    i=min(np.searchsorted(t,T),len(t)-1); s=[]
    for r in ('r0','r1'):
        P,yw,lf,am,w,gp,g,at=st(r,i)
        dl=np.linalg.norm(g-H['left'][3]); dr=np.linalg.norm(g-H['right'][3])
        s.append(f"{r} de({P[0]:+.2f},{P[1]:+.2f}) yaw{yw:+5.0f} lift{lf:.2f} arm{am:.2f} co({w[0]:+.1f},{w[1]:+.1f},{w[2]:+.1f}) kep{gp:.2f}{'*' if at else ' '} G({g[0]:+.2f},{g[1]:+.2f},{g[2]:.2f}) ngonT{dl*100:3.0f} ngonP{dr*100:3.0f}")
    print(f"{T:3d}s | "+" | ".join(s))
print('tay trai: vai',np.round(H['left'][0],2),'khuyu',np.round(H['left'][1],2),'co',np.round(H['left'][2],2),'ngon',np.round(H['left'][3],2))
print('tay phai: vai',np.round(H['right'][0],2),'khuyu',np.round(H['right'][1],2),'co',np.round(H['right'][2],2),'ngon',np.round(H['right'][3],2))
