import mujoco,numpy as np
from multiprocessing import Pool
from rig_sim import *
def f(p):
    s,n=xml(p); m=mujoco.MjModel.from_xml_string(s); d=mujoco.MjData(m); w=-20*2*np.pi/60; d.ctrl[0]=w; o=[]; last=-9
    for t in range(24000):
        mujoco.mj_step(m,d)
        if abs(d.actuator_force[0])>3e7 and d.time-last>.5:
            last=d.time; r=[]; F=np.zeros(6)
            for i,c in enumerate(d.contact[:d.ncon]):
                mujoco.mj_contactForce(m,d,i,F)
                if abs(F[0])>2e5:
                    q=[g for g in(c.geom1,c.geom2)]; r.append((*[m.body(m.geom_bodyid[g]).name or 'fixed:'+{3:'rail',6:'wall',7:'kick'}.get(int(m.geom_type[g]),'?') for g in q],c.pos.round(1).tolist(),round(F[0]/1e6,1)))
            o.append((round(d.time,1),r))
    return p,o
if __name__=='__main__':
    with Pool(4) as q:
        for p,o in q.imap(f,[dict(mu=.35)]):
            print(p,len(o)); [print('  ',x) for x in o[:4]]
