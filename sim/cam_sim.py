"""Physics of test 5: the cams push the steps by contact, gravity brings them back, the steps lift the balls. Nothing but the crank is prescribed."""
import sys; sys.path.insert(0,'../src'); sys.path.insert(0,'src'); from cam_rig import *; import mujoco; from multiprocessing import Pool
def run(a):
    name,rho,mu,crr,tx,ty,rpm,back=a; g=9810.; r=np.radians(A+tx); gv=np.array([-np.sin(r),-np.sin(np.radians(ty)),-np.cos(r)]); gv*=g/np.linalg.norm(gv)
    X=[]; B=[]
    mesh=lambda n,m:X.append('<mesh name="%s" vertex="%s"/>'%(n,' '.join('%.4f'%v for v in tm(m).vertices.ravel())))
    for i,q in enumerate(lane()): mesh(f'f{i}',q); B.append(f'<geom type="mesh" mesh="f{i}"/>')
    for i,q in enumerate(step()): mesh(f's{i}',q)
    for i in range(N):
        z=RC+E*np.sin(np.radians(PH0+DPH*i)); B.append(f'<body name="s{i}" pos="{i*P} 0 {z+.05}"><freejoint/>'+''.join(f'<geom type="mesh" mesh="s{k}" density="1.05e-3"/>' for k in range(len(step())))+'</body>')
    B.append('<body name="cam"><joint name="c" axis="1 0 0" damping="0"/>'+''.join(f'<geom type="cylinder" size="{RC} 2" euler="0 90 0" pos="{i*P} {E*np.cos(np.radians(PH0+DPH*i)):.4f} {E*np.sin(np.radians(PH0+DPH*i)):.4f}" density="1.2e-3"/>' for i in range(N))+'</body>')
    nb=8
    for i in range(nb): B.append(f'<body name="b{i}" pos="{-300-20*i} 0 0"><freejoint/><geom type="sphere" size="4" density="{rho}" condim="6" friction="{mu} .05 {crr*4}" /></body>')
    xml=f'<mujoco><option timestep="1e-4" gravity="{gv[0]} {gv[1]} {gv[2]}" integrator="implicitfast" cone="elliptic" impratio="5"/><size memory="60M"/><default><geom friction="{mu} .005 .0001" solref=".0008 1" solimp=".95 .99 .02"/></default><asset>{"".join(X)}</asset><worldbody>{"".join(B)}</worldbody><actuator><velocity joint="c" kv="3e6"/></actuator></mujoco>'
    m=mujoco.MjModel.from_xml_string(xml); d=mujoco.MjData(m); T=60/rpm; w=2*np.pi/T; d.ctrl[0]=(1 if back else -1)*w
    adr=[m.jnt_qposadr[m.body(f'b{i}').jntadr[0]] for i in range(nb)]; va=[m.jnt_dofadr[m.body(f'b{i}').jntadr[0]] for i in range(nb)]; sa=[m.jnt_qposadr[m.body(f's{i}').jntadr[0]] for i in range(N)]
    for i in range(nb): m.body_gravcomp[m.body(f'b{i}').id]=1
    nxt=0; t_in={}; out={}; lost=[]; gap=0; tq=[]; tilt=0; mode='one'; 
    t0=T; end=T*(nb+6); step_=0
    while d.time<end and len(out)+len(lost)<nb:
        mujoco.mj_step(m,d); step_+=1
        if step_%20: continue
        if nxt<nb and d.time>t0+nxt*T: a_=adr[nxt]; d.qpos[a_:a_+3]=[-11.5,0,cin(-11.5)+.3]; d.qvel[va[nxt]:va[nxt]+6]=0; m.body_gravcomp[m.body(f'b{nxt}').id]=0; t_in[nxt]=d.time; nxt+=1
        ang=d.qpos[m.jnt_qposadr[m.joint('c').id]]
        for i in range(N):
            z=RC+E*np.sin(np.radians(PH0+DPH*i)+ang); gap=max(gap,d.qpos[sa[i]+2]-z) if d.time>.3 else 0; tilt=max(tilt,np.degrees(2*np.arccos(min(1,abs(d.qpos[sa[i]+3])))))
        tq.append(abs(d.actuator_force[0]))
        for i in list(t_in):
            if i in out or i in lost: continue
            p=d.qpos[adr[i]:adr[i]+3]
            if p[0]>XX+13: out[i]=d.time-t_in[i]; d.qpos[adr[i]]=600+20*i; d.qvel[va[i]:va[i]+6]=0; m.body_gravcomp[m.body(f'b{i}').id]=1
            elif p[2]<0 or abs(p[1])>9 or p[2]>60: lost.append(i); d.qpos[adr[i]]=-600-20*i; d.qvel[va[i]:va[i]+6]=0; m.body_gravcomp[m.body(f'b{i}').id]=1
    where=[np.round(d.qpos[adr[i]:adr[i]+3],1).tolist() for i in t_in if i not in out and i not in lost]
    return '%-34s through %d of %d, lost %d, turns each %.1f..%.1f | step off its cam at most %.2f mm, leaning %.1f deg | crank torque mean %.2f peak(99%%) %.2f N mm%s'%(name,len(out),nxt,len(lost),min(out.values(),default=0)/T,max(out.values(),default=0)/T,gap,tilt,np.mean(tq)/1e6,np.percentile(tq,99)/1e6,' STUCK at '+str(where) if where else '')
S_,P_=7.8e-3,1.24e-3
if __name__=='__main__':
    J=[('steel, level, 20 rpm',S_,.3,.055,0,0,20,0),('steel, tilt +1/+1',S_,.3,.055,1,1,20,0),('steel, tilt -1/-1',S_,.3,.055,-1,-1,20,0),('steel, rough plastic (0.5)',S_,.5,.055,0,0,20,0),('PLA ball, level',P_,.3,.055,0,0,20,0),('steel, fast 60 rpm',S_,.3,.055,0,0,60,0),('steel, cranked backwards',S_,.3,.055,0,0,20,1)]
    with Pool(2) as p:
        for s in p.imap(run,J): print(s,flush=True)
