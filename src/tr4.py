import test_entry as T, te8, mujoco, numpy as np, sys
k,p,_=te8.J[sys.argv[1]]; s,n,w,j,done=(T.wheel if k=='wheel' else T.screw)(p); m=mujoco.MjModel.from_xml_string(s); d=mujoco.MjData(m); d.ctrl[0]=w; c=0; last=0; lim=.9*m.actuator_forcerange[0,1]; seen=set()
H={}
for t in range(int(float(sys.argv[2])/.0005)):
    mujoco.mj_step(m,d)
    if t%50==0:
        for i in range(n):
            x=d.body(f'b{i}').xpos.copy(); H.setdefault(i,[]).append((round(d.time,2),*x.round(1).tolist()))
            if k=='wheel' and abs(x[1])>7 and i not in seen and len(seen)<3: seen.add(i); print('ball',i,'leaves sideways:',*H[i][-14::2],sep='\n   ')
        if k=='screw' and abs(d.actuator_force[0])>5e6 and d.time-last>1.5 and c<5:
            c+=1; last=d.time; print('T=%.2f F %.0f'%(d.time,abs(d.actuator_force[0])/1e6),[tuple(d.body(f'b{i}').xpos.round(1).tolist()) for i in range(n)])
            for q in range(d.ncon):
                f=np.zeros(6); mujoco.mj_contactForce(m,d,q,f); g=d.contact[q]
                if f[0]>3e5: print('   ',m.body(m.geom(g.geom1).bodyid[0]).name,m.body(m.geom(g.geom2).bodyid[0]).name,m.geom(g.geom2).id,m.geom(g.geom2).type,'at',g.pos.round(1),'n',g.frame[:3].round(2),'F %.0f mN'%(f[0]/1e3))
