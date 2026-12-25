import test_entry as T, mujoco, numpy as np, sys
W=dict(N=9,dc=.95,pr=.6,stop=-3,roof=14,gz=12,fl=5,n=4)
V=[W|dict(phi=60),W|dict(phi=60,dc=2.),W|dict(phi=90)][int(sys.argv[1])]
s,n,w,j,done=T.wheel(V); m=mujoco.MjModel.from_xml_string(s); d=mujoco.MjData(m); d.ctrl[0]=w; c=0
for t in range(12000):
    mujoco.mj_step(m,d)
    if t%800==0:
        print('%.1f q%.0f F%.1f'%(d.time,np.degrees(d.qpos[0]),d.actuator_force[0]/1e6),*['(%.1f %.1f)'%tuple(d.body(f'b{i}').xpos[[0,2]]) for i in range(3)])
        if abs(d.actuator_force[0])>2e7 and c<2:
            c+=1
            for k in range(d.ncon):
                f=np.zeros(6); mujoco.mj_contactForce(m,d,k,f); g=d.contact[k]
                if f[0]>1e4: print('   ',m.body(m.geom(g.geom1).bodyid[0]).name,m.body(m.geom(g.geom2).bodyid[0]).name,'at',g.pos.round(1),'n',g.frame[:3].round(2),'F %.0f mN'%(f[0]/1e3))
