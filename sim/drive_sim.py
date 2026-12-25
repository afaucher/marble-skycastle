"""Base drive with real forces. Eleven loose parts: every gear sits with its real clearance on its two-flat shaft, sleeves turn in bearing rings
(ring friction .02), the wheel shaft turns in its plain printed holes. Teeth push on teeth. Drive = a push on the crank knob, or torque on the motor pinion.
Axial frame: every body is written with its shaft along local z."""
import sys,os,time; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))+'/../src'); import drive_rig as D; from drive_rig import *; import mujoco
from mesh_sim import play
def teeth(g,n,tw,W,ns,drf=.45):
    f=g.slice(1e-3); pts=np.concatenate(f.to_polygons()); r=np.hypot(*pts.T); rf=9e9
    c=[p for p in f.to_polygons()]; o=max(c,key=lambda p:np.hypot(*p.T).max()); rf=float(np.hypot(*o.T).min())+drf; k_=r>r.max()-.05; a=np.angle(np.mean(np.exp(1j*n*np.arctan2(pts[k_,1],pts[k_,0]))))/n; w=np.pi/n; R=40; po=[]; bad=0; z=np.linspace(0,W,ns+1)
    for k in range(n):
        c=a+2*np.pi*k/n; t=(f^CS([[(0,0),(R*np.cos(c-w),R*np.sin(c-w)),(R*np.cos(c+w),R*np.sin(c+w))]]))-CS.circle(rf,200); h=t.hull(); bad=max(bad,h.area()-t.area()); q=np.concatenate(h.to_polygons())
        for z0,z1 in zip(z,z[1:]): po.append(np.array([(*(np.array([[np.cos(b),-np.sin(b)],[np.sin(b),np.cos(b)]])@p),zz) for zz in(z0,z1) for b in[np.radians(tw*zz/W)] for p in q]))
    return po,bad
def thread(b,L=20.,seg=10):      # worm thread as short convex blocks
    p=np.pi; t=np.tan(np.radians(30)); u=lambda r:p/4-b/2-(r-6)*t; o=[]; dz=p*seg/360
    def sec(z): a=2*np.pi*z/p; return [(r*np.cos(a),r*np.sin(a),z+s*u(r)) for r in(5.,6.7) for s in(-1,1)]
    for z in np.arange(1.,L-1.,dz): o.append(np.array(sec(z)+sec(z+dz)))
    return o
def crownteeth(c):
    o=[]; bad=0; c=c.trim_by_plane([0,0,-1],11.05)
    for k in range(36):
        q=c.rotate([0,0,-(5+10*k)])
        for x0,x1 in zip((14.5,16.,17.5,18.8),(16.,17.5,18.8,20.1)):
          for zz in((-14,-12.05),(-12.05,-10)):
            h=q^M.hull_points([(x,s*x*np.tan(np.radians(5)),z) for x in(x0,x1) for s in(-1,1) for z in zz]); H=h.hull()
            if h.volume()<.05: continue
            bad=max(bad,(H.volume()-h.volume())/(x1-x0)/(zz[1]-zz[0] if zz[0]>-14 else .95)/2); a=np.radians(5+10*k); v=tm(H).vertices; o.append(v@np.array([[np.cos(a),np.sin(a),0],[-np.sin(a),np.cos(a),0],[0,0,1]]))
    return o,bad
def phase(a,b,rot_,N):      # turn b until it sits in the middle of the free play
    ok=[i for i in range(48) if (a^rot_(b,360/N*i/48)).volume()<2e-4]; assert ok
    i=ok[0]; lo,hi=play(lambda q:(a^rot_(b,float(q))).volume()<2e-4,360/N*i/48,200/N); return (lo+hi)/2
def model(drive,mu,swell,dt,ring_mu=.02,CL=.15):
    from drive_mesh import solids,rot; mg,cp,wo,mp,cr,ww=solids(swell); main,st,wd,mpp=placed()
    pc=phase(cp,cr,rot['stub'],36); pw=phase(wo,ww,rot['wheel'],18); pm=phase(mg,mp,rot['motor'],12)
    b=B-2.13*swell; X=[]; nm=[0]
    def mesh(V): n='m%d'%nm[0]; nm[0]+=1; X.append('<mesh name="%s" vertex="%s"/>'%(n,' '.join('%.5f'%v for v in np.asarray(V).ravel()))); return n
    G=lambda V,ct,ca,nme='':f'<geom type="mesh" mesh="{mesh(V)}" contype="{ct}" conaffinity="{ca}" density="0"{nme}/>'
    cy=lambda r,z0,z1,ct,ca,n='',d=0,x=0,y=0:f'<geom type="cylinder" size="{r} {(z1-z0)/2}" pos="{x} {y} {(z0+z1)/2}" contype="{ct}" conaffinity="{ca}" density="{d}"'+(f' name="{n}"' if n else '')+'/>'
    mass=lambda r,z0,z1,x=0,y=0:cy(r,z0,z1,0,0,'',1.15e-3,x,y)
    def facets(R,z0,z1,ang,w,ct,ca,extra='',n=''):      # flats round a hole
        o=''
        for i,(th,ww_,sh) in enumerate([(t,w,0) if np.isscalar(t) else t for t in ang]):
            a=np.radians(th); c=np.array([np.cos(a),np.sin(a)])*(R+.55)+np.array([-np.sin(a),np.cos(a)])*sh; o+=f'<geom type="box" size=".55 {ww_} {(z1-z0)/2}" pos="{c[0]:.5f} {c[1]:.5f} {(z0+z1)/2}" euler="0 0 {th}" contype="{ct}" conaffinity="{ca}" density="0"'+(f' name="{n}{i}"' if n else '')+f' {extra}/>'
        return o
    def bore_(z0,z1):      # two-flat bore, its walls modelled at both ends where they carry
        L=z1-z0; S=[(z0,z1)] if L<4.5 else [(z0,z0+2),(z1-2,z1)]; A_=[(t,.52,0) for s in(0,180) for t in(s-44,s-22,s,s+22,s+44)]
        return ''.join(facets(2.5+CL,p,q,A_,.5,8,13)+''.join(f'<geom type="box" size="1.5 .55 {(q-p)/2}" pos="0 {s*(2+CL+.55)} {(p+q)/2}" contype="8" conaffinity="13" density="0"/>' for s in(-1,1)) for p,q in S)
    def shaft(L,notch,cl,head,n,ct):      # local z from the T head (0) towards the free end
        ang=np.radians(np.r_[np.linspace(-53.13,53.13,12),np.linspace(126.87,233.13,12)]); P=[(2.5*np.cos(a),2.5*np.sin(a)) for a in ang]
        return G([(x,y,z) for x,y in P for z in(0,L)],ct,8|(1 if ct&2 else 0),f' name="{n}"')+f'<geom type="box" size="4.5 2 1" pos="0 0 1" contype="{ct}" conaffinity="9" density="0" name="{n}_head"/>'+''.join(cy(4.4,z,z+1.76,ct,9,f'{n}_{k}') for k,z in cl)+mass(2.3,0,L)
    W=[]; ring='friction="%g .005 .0001" priority="1"'%ring_mu; full=[(t,.62,0) for t in range(0,360,15)]
    W.append(f'<body pos="0 0 {ZA}" euler="0 90 0">'+facets(4.485,XA-3.,XA+3.,full,.62,1,0,ring,'rA')+facets(4.485,XB-3.5,XB+3.5,full,.62,1,0,ring,'rB')+'</body>')
    W.append('<body pos="0 0 0">'+facets(4.485,-1.96,5.04,full,.62,1,0,ring,'rC')+'</body>'); hole=[(45,1.9,-.6),(135,1.9,.6)]+[(t,.75,0) for t in range(165,376,30)]
    W.append(f'<body pos="{XW} 0 -3" euler="-90 0 0">'+facets(2.7,-6.9,-3.9,hole,.75,1,0,'','e1')+facets(2.7,15.,18.,hole,.75,1,0,'','e2')+'</body>')
    bod=lambda n,fr,ph,s:W.append(f'<body name="{n}" {fr}><freejoint/>'+s+'</body>'); am=f'pos="0 0 {ZA}" euler="0 90 0"'; toz=np.array([[0,0,-1.],[0,1,0],[1,0,0]])
    ws=lambda V,x:np.asarray(V)+[0,0,x]
    # long shaft: written along +x with its head at the motor end
    sg=shaft(MS[0],0,[],2,'ms',4); Lm=MS[0]; end=HD-Lm; P=[(2.5*np.cos(a),2.5*np.sin(a)) for a in np.radians(np.r_[np.linspace(-53.13,53.13,12),np.linspace(126.87,233.13,12)])]
    s=G([(x,y,z) for x,y in P for z in(end,HD)],4,8,' name="ms"')+f'<geom type="box" size="4.5 2 1" pos="0 0 {HD-1}" contype="4" conaffinity="9" density="0" name="ms_head"/>'+''.join(cy(4.4,z,z+1.76,4,9 if k!='c2' else 8,'ms_'+k) for k,z in(('c1',XP-5.35),('c2',XA+3.6),('c3',XW-11.85),('c6',CK+4.05),('c7',CK-1.85)) if drive=='crank' or k in('c1','c2','c3'))+mass(2.3,end,HD); bod('ms',am,0,s)
    pt,b1=teeth(spur(12,1.,7.,b-2.13*swell),12,0,7.,2); x0=XP-3.5
    bod('pinion',am,0,''.join(G(ws(V,x0),16,32) for V in pt)+bore_(x0,XB+3.35)+cy(5.8,x0+7.1,XB-3.55,2,1,'pin_hub')+cy(4.46,x0+7.1,XB+3.35,2,1)+mass(5.,x0,XB-3.5))
    x0=XW-10; bw=BW-2.31*swell; n1=XA-3.55; n2=XA+3.4
    bod('worm',am,0,''.join(G(ws(V,x0),64,128) for V in thread(bw))+bore_(x0,n2)+cy(4.46,n1,n2,2,1)+mass(5.6,x0,n1))
    gt,b2=teeth(spur(42,.8,5.,b),42,0,5.,1); hub=XB+3.55
    bod('gear42',am,0,(''.join(G(ws(V,GX0),256,512) for V in gt) if drive=='motor' else '')+bore_(hub,GX1)+cy(6.,hub,GX0+.1,2,1,'g42_hub')+mass(15.,GX0,GX1))
    if drive=='crank': bod('crank',am,0,bore_(CK,CK+4)+mass(5.5,CK,CK+4)+mass(5.,CK,CK+4,0,-8.5)+mass(3.,CK-9,CK+4,0,-17.))
    # upright stub with pointer; crown; sleeve
    f0=f'euler="0 0 {pc}"'
    bod('stub',f0,0,G([(x,y,z) for x,y in P for z in(-14.05,12.35)],4,8,' name="st"')+'<geom type="box" size="4.5 2 1" pos="0 0 -13.05" contype="4" conaffinity="8" density="0" name="st_head"/>'+cy(6.,5.12,6.6,2|4,9,'st_pointer')+mass(2.3,-14,12)+mass(6.,5.1,8.8))
    ct_,b3=crownteeth(cr if swell==0 else cr); bod('crown',f0,0,''.join(G(V,32,16) for V in ct_)+bore_(-12.,-8.9)+facets(11.4,-10.5,-8.9,[(t,1.5,0) for t in range(0,360,15)],1.5,8,13)+mass(14.,-12,-9.5))
    bod('sleeve',f0,0,bore_(-8.9,4.85)+facets(11.4,-8.9,-7.3,[(t,1.5,0) for t in range(0,360,15)],1.5,8,13)+cy(6.,-8.9,-2.0,2,1,'sl_flange')+cy(4.46,-2.1,4.85,2,1)+mass(5.,-8.9,4.8))
    f0=f'pos="{XW} 0 -3" euler="-90 0 0"'; q=np.radians(-pw); wq='pos="%g 0 -3" quat="%.8f %.8f %.8f %.8f"'%(XW,*qmul((np.cos(np.radians(pw)/2),0,np.sin(np.radians(pw)/2),0),(np.cos(-np.pi/4),np.sin(-np.pi/4),0,0)))
    bod('wshaft',wq,0,G([(x,y,z) for x,y in P for z in(-9.05,-9.05+WS[0])],4|2,9,' name="ws"')+'<geom type="box" size="4.5 2 1" pos="0 0 -8.05" contype="6" conaffinity="9" density="0" name="ws_head"/>'+cy(4.4,18.2,19.96,6,9,'ws_clip')+mass(2.3,-9,13))
    wt,b4=teeth(wheel_(bw),18,float(np.degrees(7*np.tan(np.radians(ms.WH))/(9/np.cos(np.radians(ms.WH))))),7.,4); bod('wwheel',wq,0,''.join(G(ws(V,-3.5),128,64) for V in wt)+bore_(-3.5,7.8)+mass(8.5,-3.5,3.5))
    bod('gdrive',wq,0,bore_(8.,14.7)+mass(15.,8,13))
    if drive=='motor':
        mt,b5=teeth(spur(12,.8,5.,b),12,0,5.,1); W.append(f'<body name="mp" pos="0 {YM} {ZA}" quat="%.8f %.8f %.8f %.8f"><joint name="mj" type="hinge" axis="0 0 1" armature="3e2"/>'%qmul((np.cos(np.radians(pm)/2),np.sin(np.radians(pm)/2),0,0),(np.cos(np.pi/4),0,np.sin(np.pi/4),0))+''.join(G(ws(V,GX0),512,256) for V in mt)+mass(4.8,GX0,GX1)+'</body>')
    xml=f'<mujoco><compiler angle="degree"/><option timestep="{dt}" gravity="0 0 -9810" integrator="implicitfast" cone="elliptic" impratio="5"/><size memory="200M"/><default><geom friction="{mu} .005 .0001" solref="{max(6e-4,2.5*dt)} 1" solimp=".98 .998 .004"/></default><asset>{"".join(X)}</asset><worldbody>{"".join(W)}</worldbody></mujoco>'
    return mujoco.MjModel.from_xml_string(xml),(b1,b2,b3,b4)
def qmul(a,b): w,x,y,z=a; W_,X_,Y_,Z_=b; return (w*W_-x*X_-y*Y_-z*Z_,w*X_+x*W_+y*Z_-z*Y_,w*Y_-x*Z_+y*W_+z*X_,w*Z_+x*Y_-y*X_+z*W_)
def run(name,drive,mu,swell,dirn=1,T_=6.,dt=1e-4,LW=7.,LC=3.,rpm=60,cap=1e7,CL=.15):
    t_=time.time(); m,info=model(drive,mu,swell,dt,CL=CL); d=mujoco.MjData(m); bid=lambda n:m.body(n).id; B_={n:bid(n) for n in('ms','pinion','worm','gear42','stub','crown','sleeve','wshaft','wwheel','gdrive')}
    w=dirn*rpm*2*np.pi/60; ang=dict.fromkeys(B_,0.); F=0.; k=0; Fs=[]; dep=0.; lag=[]; ax={}; deep={}; wk=np.zeros(4); jam=None; last=0.; pw_in=0.; tilt=dict(ms=0.,worm=0.,crown=0.,wwheel=0.); setup=time.time()-t_
    axis={n:(0 if n in('ms','pinion','worm','gear42') else 2 if n in('stub','crown','sleeve') else 1) for n in B_}; ids=np.array(list(B_.values())); ai=np.array([axis[n] for n in B_]); A_=np.zeros(len(B_)); names=[m.geom(i).name for i in range(m.ngeom)]; sg=lambda x:np.tanh(x/.05)
    if drive=='crank': C=bid('crank')
    f6=np.zeros(6); N=int(T_/dt); W0=[]
    for k in range(1,N+1):
        d.xfrc_applied[:]=0; tr=w*min(1,d.time/.3)
        if drive=='crank':
            R=d.xmat[C].reshape(3,3); u=R[:,2]; om=u@d.cvel[C][:3]; F=np.clip(F+(tr-om)*1.5e2*dt/1e-4,-cap,cap); h=R@np.array([0,-17.,CK-4.5]); f=np.cross(u,R@np.array([0,-1.,0]))*F; d.xfrc_applied[C][:3]=f; d.xfrc_applied[C][3:]=np.cross(d.xpos[C]+h-d.xipos[C],f)
        else:
            om=d.qvel[m.joint('mj').dofadr[0]]; F=np.clip(F+(-tr*3.5-om)*4e3*dt/1e-4,-4.3e7,4.3e7); d.qfrc_applied[m.joint('mj').dofadr[0]]=F
        g=B_['gdrive']; o=d.cvel[g][1]; p=np.array([XW,10.5,14.]); up=min(1,d.time/.3); f=np.array([-dirn*up*LW/17*1e6,0,-up*LW/17*.36*1e6]); d.xfrc_applied[g][:3]=f; d.xfrc_applied[g][3:]=np.cross(p-d.xipos[g],f)      # next gear pushes back at the top of the 34-tooth gear
        s=B_['stub']; d.xfrc_applied[s][5]=dirn*up*LC*1e6; d.xfrc_applied[s][2]=-2e5      # screw: brake torque and 0.2 N of its weight
        if d.time>.8:      # work done by the hand (or motor), by the brake on the screw and by the brake on the wheel gear, N.mm
            if drive=='crank': vv=np.zeros(6); mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_XBODY,C,vv,0); wk[0]+=(d.xfrc_applied[C][:3]@(vv[3:]+np.cross(vv[:3],h)))*dt*1e-6
            else: wk[0]+=F*om*dt*1e-6
            wk[1]+=d.xfrc_applied[s][5]*d.cvel[s][2]*dt*1e-6
            for q_,b_ in((2,g),(3,s)): vv=np.zeros(6); mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_BODY,b_,vv,0); wk[q_]+=(d.xfrc_applied[b_][:3]@vv[3:]+(d.xfrc_applied[b_][3:]@vv[:3] if q_==2 else 0))*dt*1e-6
        mujoco.mj_step(m,d); A_+=d.cvel[ids,ai]*dt
        if k%20==0 and d.time>.8: Fs.append(F*1e-6); lag.append(A_[[list(B_).index(n) for n in('ms','crown','wwheel')]].copy())
        if k%100==0 and d.time>.5:
            S={}
            for i in range(d.ncon):
                c=d.contact[i]; a,b=names[c.geom1],names[c.geom2]; t=None; ct=int(m.geom_contype[c.geom1]); key='teeth' if ct>=16 else 'shaft in bore' if 'ms' in(a,b) or 'st' in(a,b) or 'ws' in(a,b) else 'clips, faces, bearings'; deep.setdefault(key,[]).append(-c.dist)
                for q in(a,b):
                    if q[:2] in('rA','rB','rC','e1','e2'): t=q[:2]
                    elif q[:3] in('ms_','st_','ws_') and t is None: t=q
                if t is None: continue
                mujoco.mj_contactForce(m,d,i,f6); fw=c.frame.reshape(3,3).T@f6[:3]*1e-6; fw=fw if names[c.geom1][:2]==t[:2] else -fw; S[t]=S.get(t,0)+(fw if t[0]!='m' and t[0]!='s' and t[0]!='w' else np.abs(fw))
            for q,v in S.items(): ax.setdefault(q,[]).append(v)
            for n,j in(('ms',0),('worm',0),('crown',2),('wwheel',1)): tilt[n]=max(tilt[n],np.degrees(np.arccos(min(1,abs(d.xmat[B_[n]].reshape(3,3)[j,2])))))
        if k%int(.5/dt)==0:
            if not np.isfinite(d.qpos).all(): jam=-1; break
            if d.time>1.4 and abs(A_[0]-last)<.25*abs(w)*.5: jam=d.time; break
            last=A_[0]
    L=np.array(lag); th=np.abs(L[-1]-L[0]) if len(L)>1 else np.zeros(3); F_=np.array(Fs) if len(Fs) else np.zeros(1); F_=F_*np.sign(F_.mean()); F_=F_[:len(F_)//25*25].reshape(-1,25).mean(1); un='push on knob %.3f mean, %.3f 99%%, %.3f max N' if drive=='crank' else 'motor-pinion torque %.2f mean, %.2f 99%%, %.2f max N.mm'
    o='%-34s %s| main shaft %.2f turns, crown 1:%.3f, worm wheel 1:%.2f | '%(name,'JAMMED at %.1f s '%jam if jam else 'ran %.0f s '%d.time,th[0]/2/np.pi,th[0]/max(th[1],1e-9),th[0]/max(th[2],1e-9))+un%(F_.mean(),np.percentile(F_,99),F_.max())+' | work N.mm: in %.2f, screw %.2f, wheel %.2f, weight %.2f'%tuple(wk)+' | sinks in (99%, max mm) '+', '.join('%s %.3f %.3f'%(q,np.percentile(v,99),max(v)) for q,v in deep.items())+' | tilt deg '+' '.join('%s %.2f'%x for x in tilt.items())
    o+='\n     99%% loads N: '+', '.join('%s (%s)'%(q,' '.join('%.2f'%x for x in np.percentile(np.abs(np.array(v)),99,axis=0))) for q,v in sorted(ax.items()))+' | %.0f s + %.0f s, hull error %s'%(setup,time.time()-t_-setup,np.round(info,3).tolist()); return o
J=dict(a3=('crank, friction 0.3','crank',.3,0),a5=('crank, friction 0.5','crank',.5,0),af=('crank, 0.3, teeth 0.05 fat','crank',.3,.05),r5=('crank backwards, 0.5','crank',.5,0,-1),m3=('motor, friction 0.3','motor',.3,0),m5=('motor, friction 0.5','motor',.5,0),mf=('motor, 0.3, teeth 0.05 fat','motor',.3,.05),
 h3=('crank, 0.3, half time step','crank',.3,0,1,3.,5e-5),f0=('crank, friction 0.05, no loads','crank',.05,0,1,4.,1e-4,0.,0.))
if __name__=='__main__':
    for n in sys.argv[1:]: print(run(*J[n]),flush=True)
