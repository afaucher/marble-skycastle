import test_entry as T, mujoco, numpy as np, sys
def tr(k,p,Tm,ids,dt,t0=0):
    s,n,w,j,done=(T.wheel if k=='wheel' else T.screw)(p); m=mujoco.MjModel.from_xml_string(s); d=mujoco.MjData(m); d.ctrl[0]=w
    for t in range(int(Tm/.0005)):
        mujoco.mj_step(m,d)
        if t*.0005>=t0 and t%int(dt/.0005)==0:
            c=[(m.geom(d.contact[i].geom1).bodyid[0],m.geom(d.contact[i].geom2).bodyid[0]) for i in range(d.ncon)]
            print('%.2f F%.0f '%(d.time,abs(d.actuator_force[0])/1e6),' '.join('b%d(%.1f %.1f %.1f)'%(i,*d.body(f'b{i}').xpos) for i in ids),flush=True)
W=dict(dc=.95,pr=.6,stop=4,gz=4.3); S=dict(rf=12.6,rd=13,stop=2.6,gz=3.4)
if sys.argv[1]=='s': tr('screw',S,24,(0,1,2,3),.6)
if sys.argv[1]=='w': tr('wheel',W|dict(phi=90),9,(0,1,2,3,4),.25)
