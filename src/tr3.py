import test_entry as T, mujoco, numpy as np, sys
W=dict(N=9,dc=.95,pr=.7,stop=-3,roof=14,gz=12,fl=5,n=4)
V=[W|dict(phi=90,rake=20),W|dict(phi=60,rake=45),W|dict(phi=75,rake=30)][int(sys.argv[1])]
s,n,w,j,done=T.wheel(V); m=mujoco.MjModel.from_xml_string(s); d=mujoco.MjData(m); d.ctrl[0]=w; c=0
for t in range(18000):
    mujoco.mj_step(m,d)
    if t%500==0:
        a=(100-np.degrees(d.qpos[0]))
        tt=[(k*40+20-np.degrees(d.qpos[0]))%360 for k in range(9)]; near=[round(x) for x in tt if 150<x<250]
        print('%.2f F%.1f teeth %s'%(d.time,d.actuator_force[0]/1e6,near),*['(%.1f %.1f)'%tuple(d.body(f'b{i}').xpos[[0,2]]) for i in range(3)])
        if abs(d.actuator_force[0])>5e6 and c<2:
            c+=1
            for k in range(d.ncon):
                f=np.zeros(6); mujoco.mj_contactForce(m,d,k,f); g=d.contact[k]
                if f[0]>5e4: print('   ',m.body(m.geom(g.geom1).bodyid[0]).name,m.body(m.geom(g.geom2).bodyid[0]).name,'at',g.pos.round(1),'n',g.frame[:3].round(2),'F %.0f mN'%(f[0]/1e3))
