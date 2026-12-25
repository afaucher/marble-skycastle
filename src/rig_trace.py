import mujoco,numpy as np
from rig_sim import *
s,n=xml(dict(mu=.25)); m=mujoco.MjModel.from_xml_string(s); d=mujoco.MjData(m); d.ctrl[0]=-20*2*np.pi/60; H=[[] for _ in range(n)]
print('contacts at start',[(m.geom(c.geom1).type,m.geom(c.geom2).type,round(c.dist,2)) for c in d.contact])
for t in range(40000):
    mujoco.mj_step(m,d)
    if t%200==0:
        for i in range(n): H[i].append(np.r_[d.time,d.body(f'b{i}').xpos])
for i in range(n):
    h=np.array(H[i]); k=np.argmax(h[:,3]<28) if (h[:,3]<28).any() else len(h)-1
    print('ball',i,'top z %.1f'%h[:,3].max()); print(h[max(0,k-7):k+1].round(1).tolist())
