"""Test 5 from the crank: a hand force on the crank handle is the only drive. The gear teeth, both shafts in their holes (free to rattle),
the end stops, cams, steps and balls all work by contact and friction."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))+'/../src'); import cam_rig as cr; from cam_rig import *; import mujoco, time
from multiprocessing import Pool
def teeth(g,n,tw,W,ns):      # convex pieces of each tooth, from the printed gear's own outline
    f=g.slice(1e-3); po=[];z=np.linspace(0,W,ns+1); rf=float(np.hypot(*np.concatenate(f.to_polygons()).T).min())+.45; bad=0
    pts=np.concatenate(f.to_polygons()); r=np.hypot(*pts.T); tip=pts[np.argmax(r)]
    # tooth centres: where the outline is far out, folded to one pitch
    a=np.angle(np.mean(np.exp(1j*n*np.arctan2(pts[r>r.max()-.05,1],pts[r>r.max()-.05,0]))))/n
    w=np.pi/n; R=20
    for k in range(n):
        c=a+2*np.pi*k/n; t=(f^CS([[(0,0),(R*np.cos(c-w),R*np.sin(c-w)),(R*np.cos(c+w),R*np.sin(c+w))]]))-CS.circle(rf,200); h=t.hull(); bad=max(bad,(h.area()-t.area()))
        q=np.concatenate(h.to_polygons())
        for z0,z1 in zip(z,z[1:]): po.append(np.array([(*(np.array([[np.cos(b),-np.sin(b)],[np.sin(b),np.cos(b)]])@p),zz) for zz in(z0,z1) for b in[np.radians(tw*zz/W)] for p in q]))
    return po,bad
def model(rho,mu,crr,tx,ty,swell):
    cr.B_=.2-2.13*swell; r=np.radians(A+tx); gv=np.array([-np.sin(r),-np.sin(np.radians(ty)),-np.cos(r)]); gv*=9810/np.linalg.norm(gv); X=[];W=[]
    mesh=lambda n,V:X.append('<mesh name="%s" vertex="%s"/>'%(n,' '.join('%.5f'%v for v in np.asarray(V).ravel())))
    for i,q in enumerate(lane()): mesh(f'f{i}',tm(q).vertices); W.append(f'<geom type="mesh" mesh="f{i}" contype="1" conaffinity="6"/>')
    def bore(x0,x1,R=4.45):      # the printed teardrop hole as flat facets; its two lower flats meet in a point
        o=[]
        for th in[-45,-135]+list(range(-15,196,30)):
            a=np.radians(th); t=np.array([-np.sin(a),np.cos(a)]); n=np.array([np.cos(a),np.sin(a)]); low=th in(-45,-135); s=(-1 if th==-45 else 1)*1.6 if low else 0; c=n*(R+1)+t*s
            o.append(f'<geom type="box" size="{(x1-x0)/2} 1 {2.8 if low else 1.2}" pos="{(x0+x1)/2} {c[0]:.5f} {c[1]:.5f}" euler="{th} 0 0" contype="8" conaffinity="16"/>')
        return ''.join(o)
    W+=[bore(-11.6,-7.6),bore(XX+.05,XX+4),f'<body pos="{GX} {SK} 0" euler="0 {A} 0">{bore(T0,T1)}</body>']
    ns=len(step()); [mesh(f's{i}',tm(q).vertices) for i,q in enumerate(step())]
    for i in range(N): W.append(f'<body name="s{i}" pos="{i*P} 0 {RC+E*np.sin(np.radians(PH0+DPH*i))+.05}"><freejoint/>'+''.join(f'<geom type="mesh" mesh="s{k}" density="1.05e-3" contype="2" conaffinity="7"/>' for k in range(ns))+'</body>')
    tw=np.degrees(9*np.tan(np.radians(-22.))/(20*(1/np.cos(np.radians(22)))/2)); g1,b1=teeth(cr.pitchgear(1),20,float(tw),9.,9); g2,b2=teeth(cr.pitchgear(0),20,0.,6.,1)
    toX=lambda V,z,x:np.c_[V[:,2]+z+x,V[:,1],-V[:,0]]      # rotate([0,90,0]): x->-z, z->x
    [mesh(f'a{i}',toX(V,-4.5,GX)) for i,V in enumerate(g1)]; [mesh(f'd{i}',toX(V,-3.,0.)) for i,V in enumerate(g2)]
    cy=lambda x0,x1,r,ct,ca,y=0,z=0,d=1.05e-3:f'<geom type="cylinder" size="{r} {(x1-x0)/2}" euler="0 90 0" pos="{(x0+x1)/2} {y:.5f} {z:.5f}" density="{d}" contype="{ct}" conaffinity="{ca}"/>'
    W.append('<body name="cam"><freejoint/>'+''.join(cy(i*P-2,i*P+2,RC,1,2,E*np.cos(np.radians(PH0+DPH*i)),E*np.sin(np.radians(PH0+DPH*i))) for i in range(N))+cy(-12.01,-2.05,BO,16,8)+cy((N-1)*P+2,(N-1)*P+13.4,BO,16,8)+cy(GX-4.5,GX+4.49,8.,16,8)+cy(XX+4.75,XX+8.75,6.2,16,8)+cy(2,(N-1)*P-2,2.6,0,0)+''.join(f'<geom type="mesh" mesh="a{i}" density="1.05e-3" contype="32" conaffinity="64"/>' for i in range(len(g1)))+'</body>')
    W.append(f'<body name="drv" pos="{GX} {SK} 0" euler="0 {A} 0"><freejoint/>'+cy(2.99,T1+.4,BO,16,8)+cy(-3,3,8.,16,8)+cy(T1+.7,T1+4.7,6.2,16,8)+cy(-13,-3,4.5,0,0)+cy(-13,-9,4.5,0,0,0,5.5)+cy(-21,-13,3.,0,0,0,11.)+''.join(f'<geom type="mesh" mesh="d{i}" density="1.05e-3" contype="64" conaffinity="32"/>' for i in range(len(g2)))+'</body>')
    for i in range(4): W.append(f'<body name="b{i}" pos="{-300-20*i} 0 0" gravcomp="1"><freejoint/><geom type="sphere" size="4" density="{rho}" condim="6" friction="{mu} .05 {crr*4}" contype="4" conaffinity="7"/></body>')
    xml=f'<mujoco><compiler angle="degree"/><option timestep="1e-4" gravity="{gv[0]} {gv[1]} {gv[2]}" integrator="implicitfast" cone="elliptic" impratio="5"/><size memory="100M"/><default><geom friction="{mu} .005 .0001" solref=".0006 1" solimp=".95 .99 .01"/></default><asset>{"".join(X)}</asset><worldbody>{"".join(W)}</worldbody></mujoco>'
    return mujoco.MjModel.from_xml_string(xml),(b1,b2,len(g1),len(g2))
def run(a):
    name,rho,mu,crr,tx,ty,rpm,swell,cap=a; t_=time.time(); m,info=model(rho,mu,crr,tx,ty,swell); d=mujoco.MjData(m); T=60/rpm; w=2*np.pi/T; nb=4
    bid=lambda n:m.body(n).id; q=lambda n:m.jnt_qposadr[m.body(n).jntadr[0]]; v=lambda n:m.jnt_dofadr[m.body(n).jntadr[0]]; D,C=bid('drv'),bid('cam'); ba=[q(f'b{i}') for i in range(nb)]; bv=[v(f'b{i}') for i in range(nb)]
    th=tc=0.; Fs=[]; seg=[]; nxt=0; tin={}; out={}; lost=[]; F=0.; last=(0,0); jam=None; k=0; hop=0; dep=0; end=T*11
    while d.time<end and len(out)+len(lost)<nb:
        R=d.xmat[D].reshape(3,3); om=(R[:,0]@d.cvel[D][:3]); ramp=min(1,d.time/.3)
        F=np.clip(F+ (w*ramp-om)*4e2,-cap,cap)      # the hand: pushes the handle as hard as it needs to keep the speed, up to a limit
        h=R@np.array([-17.,0,11.]); tdir=np.cross(R[:,0],R@np.array([0,0,1.])); d.xfrc_applied[D]=0; f=tdir*F; d.xfrc_applied[D][:3]=f; d.xfrc_applied[D][3:]=np.cross(d.xpos[D]+h-d.xipos[D],f)
        mujoco.mj_step(m,d); k+=1; th+=om*1e-4; tc+=(d.xmat[C].reshape(3,3)[:,0]@d.cvel[C][:3])*1e-4
        if k%20: continue
        if d.time>.5: Fs.append(F*1e-6); seg.append(th+tc); hop=max(hop,np.hypot(d.xpos[D][1]-SK,d.xpos[D][2]))
        if k%2000==0 and d.ncon: 
            dep=min(dep,d.contact.dist.min())
        if nxt<nb and d.time>T*(1+nxt): i=nxt; d.qpos[ba[i]:ba[i]+3]=[-11.5,0,cin(-11.5)+.3]; d.qvel[bv[i]:bv[i]+6]=0; m.body_gravcomp[bid(f'b{i}')]=0; tin[i]=d.time; nxt+=1
        for i in list(tin):
            if i in out or i in lost: continue
            p=d.qpos[ba[i]:ba[i]+3]; bad=p[2]<0 or abs(p[1])>9 or p[2]>60
            if p[0]>XX+13 or bad: (lost.append(i) if bad else out.__setitem__(i,(d.time-tin[i])/T)); d.qpos[ba[i]]=600+20*i; d.qvel[bv[i]:bv[i]+6]=0; m.body_gravcomp[bid(f'b{i}')]=1
        if k%10000==0:
            if d.time>2 and th-last[0]<.25*w:
                jam=d.time; nm=lambda g:(m.body(m.geom_bodyid[g]).name or 'frame')+':'+(mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_MESH,m.geom_dataid[g]) if m.geom_dataid[g]>=0 else 'x%.0f r%.1f'%(m.geom_pos[g][0],m.geom_size[g][0])); L=[]
                for i in range(d.ncon):
                    c=np.zeros(6); mujoco.mj_contactForce(m,d,i,c); g=d.contact.geom[i]; L.append((c[0]/1e6,nm(g[0]),nm(g[1]),d.contact.pos[i].round(1).tolist(),d.contact.frame[i][:3].round(2).tolist()))
                print(name,'at the jam:',d.xpos[D].round(2),d.xpos[C].round(2),*['%.2f N %s'%(l[0],l[1:]) for l in sorted(L,key=lambda l:-l[0])[:14]],sep='\n  ',flush=True); break
            last=(th,tc)
    s=np.degrees(np.array(seg)); return '%-30s balls %d of %d, lost %d | crank turned %.2f, camshaft %.2f | camshaft lags/leads %.1f..%.1f deg | push on handle mean %.3f, 99%% %.3f, max %.3f N | sinks in %.3f mm%s | %.0f s, pieces %s'%(name,len(out),nxt,len(lost),th/2/np.pi,tc/2/np.pi,s.min(),s.max(),np.mean(np.abs(Fs)),np.percentile(np.abs(Fs),99),np.max(np.abs(Fs)),-dep,' JAMMED at %.1f s'%jam if jam else '',time.time()-t_,np.round(info,3).tolist())
S_,P_=7.8e-3,1.24e-3; J=dict(level=('steel, level',S_,.3,.055,0,0,20,0,5e6),rough=('steel, rough plastic 0.5',S_,.5,.055,0,0,20,0,5e6),fat=('steel, teeth 0.05 mm fat',S_,.3,.055,0,0,20,.05,5e6),fatr=('steel, fat and rough 0.5',S_,.5,.055,0,0,20,.05,5e6),up=('steel, tilt +1/+1',S_,.3,.055,1,1,20,0,5e6),down=('steel, tilt -1/-1',S_,.3,.055,-1,-1,20,0,5e6),pla=('PLA balls, level',P_,.3,.055,0,0,20,0,5e6))
if __name__=='__main__':
    for n in sys.argv[1:]: print(run(J[n]),flush=True)
