"""The lifting wheels from the crank: a hand force on the crank handle is the only drive. Both shafts lie loose in their printed holes,
gear 1 turns gear 2 by tooth contact, and balls, paddles, rims and guides work by contact and friction. Pattern: crank_sim.py."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))+'/../src'); import wheel_rig as wr; from wheel_rig import *; import mujoco,time
from multiprocessing import Pool
PLA=1.05e-3
def ringp(cz,prof,a0,a1,st=4.):      # convex pieces of a swept outline
    n=max(1,int(np.ceil((a1-a0)/st))); A=np.radians(np.linspace(a0,a1,n+1)); return [np.array([(UX+r*np.cos(a),y,cz+r*np.sin(a)) for a in(p,q) for r,y in prof]) for p,q in zip(A,A[1:])]
def boxp(*b): x0,x1,y0,y1,z0,z1=b; return [np.array([(x,y,z) for x in(x0,x1) for y in(y0,y1) for z in(z0,z1)])]
def frame_pieces():      # every surface a ball or wheel can reach, same numbers as wheel_rig.frame() and cover()
    wall=FLOOR; fl=[(32.6,FF),(33.9,FF),(33.9,-2.1),(32.6,-3.4)]; bl=[(32.6,3.4),(33.9,3.4),(33.9,BK),(32.6,BK)]; o=[]
    for cz,a0,a1 in((C1,-60,-8),(C1,26.8,69),(C2,111,231)): 
        for p in(wall,fl,bl): o+=ringp(cz,p,a0,a1)
    o=[q for q in o if not(q[:,2].min()>39.6 and q[:,2].max()<49.9 and q[:,0].min()>-46 and abs(q[:,1]).max()<4.4)]
    for cz,a0,a1 in((C1,68.9,86),(C2,242.9,269),(C2,94,111.1)): o+=ringp(cz,RB,a0,a1)+ringp(cz,RF,a0,a1)
    o+=lead()+gatelead()+[raillead(RY,BK),raillead(CF,-RY)]
    o+=linkp(1,BK)+linkp(-1,CF)
    for c,q in((C1,-40),(C1,47),(C1,90),(C2,145),(C2,217),(C2,270)):      # arms behind and in front of the ball's track
        for y0,y1 in((YR,BK),(CF,FF)): o.append(tm(bar(pol(c,25.5,q),pol(c,32.4 if q not in(90,270) else 33.6,q),6. if q in(90,270) else 4.5,y0,y1)).vertices)
    o+=ringp(C1,PB,-8.1,27.)+boxp(-45.6,-34,4.4,BK,37,56)+boxp(-46.4,-34.2,3.6,BK,36.4,39.6)+boxp(-45.6,-41,CF,-4.4,40,48)+boxp(-46.4,-40.8,CF,-3.6,36.6,39.6)
    P=[(-6.4,-.2),(-.55,-4.59),(.55,-4.59),(4.8,-1.4),(4.8,1.5),(BK,1.5),(BK,-5.8),(-1.3,-5.8),(-6.4,-1.95)]
    for x0,x1,z in((-38.3,3.,zin),(-49.,-22.,zout)):
        for k in([3,4,5],[0,1,7,8],[1,2,6,7],[2,3,5,6]): o.append(np.array([(x,P[i][0],z(x)+P[i][1]) for x in(x0,x1) for i in k]))
    for y0,y1,t in((RY,BK,0),(CF,-RY,0),(4.4,BK,2.5),(CF,-4.4,2.5)): o.append(np.array([(x,y,z) for y in(y0,y1) for x,z in((-74,ze(-74)+t),(-49,ze(-49)+t),(-49,ze(-49)-4),(-74,ze(-74)-3.4))]))
    return o
def tooth_pieces(i,swell):      # convex tooth pieces from the printed gear outline, centred on its shaft
    f=spur(60,1.,5.,B-2.13*swell).slice(1.).rotate(3. if i==0 else 0.); R=np.concatenate(f.to_polygons()); rf=np.hypot(*R.T).min()+.4; o=[]; bad=0; w=np.pi/60
    for k in range(60):
        c=np.pi/2+(0 if i==0 else w)+k*2*w; t=(f^CS([[(0,0),(40*np.cos(c-w),40*np.sin(c-w)),(40*np.cos(c+w),40*np.sin(c+w))]]))-CS.circle(rf,240); h=t.hull(); bad=max(bad,h.area()-t.area()); q=np.concatenate(h.to_polygons()); o.append(np.array([(x,y,z) for y in(GY,GY+5) for x,z in q]))
    return o,bad
def model(rho,mu,crr,tx,ty,swell,jr,ycut):
    g=np.array([np.sin(np.radians(tx)),np.sin(np.radians(ty)),-1.]); g*=9810/np.linalg.norm(g); X=[];W=[]; no=[0]
    def mesh(V,extra): n='m%d'%no[0]; no[0]+=1; X.append('<mesh name="%s" vertex="%s"/>'%(n,' '.join('%.5f'%v for v in np.asarray(V).ravel()))); return f'<geom type="mesh" mesh="{n}" {extra}/>'
    W+=[mesh(V,'contype="1" conaffinity="6"') for V in frame_pieces()]
    def bore(cz,y0,y1,n=16):      # printed hole: flat facets reaching out to the boss, so hubs also find its end faces
        o=[]
        for k in range(n): a=2*np.pi*k/n; c=jr+1.6; o.append(f'<geom type="box" size="1.6 {(y1-y0)/2} {c*np.tan(np.pi/n):.4f}" pos="{UX+c*np.cos(a):.5f} {(y0+y1)/2} {cz+c*np.sin(a):.5f}" euler="0 {-np.degrees(a):.4f} 0" contype="8" conaffinity="16"/>')
        return ''.join(o)
    for cz in(C1,C2): W+=[bore(cz,3.4,BK),bore(cz,CF,-HB)]
    info=[]
    for i,cz in enumerate((C1,C2)):
        O=np.array([UX,0,cz]); d=(90,-90)[i]; o=[]; ow=[]; og=[]
        s=tm(shaft(i)^box(-200,200,-14,13.6,0,200)).vertices-O; o.append(mesh(s,f'density="{PLA}" contype="16" conaffinity="8"'))
        cy=lambda y0,y1,r,x=0,z=0,on=1:f'<geom type="cylinder" size="{r} {(y1-y0)/2}" euler="90 0 0" pos="{x} {(y0+y1)/2} {z}" density="{PLA}" contype="{16*on}" conaffinity="{8*on}"/>'
        ow.append(cy(-HW,3,5.5)); og.append(cy(GY,GY+5,5.5)); o.append(cy(13.7,16.3,4.))
        prof=([(22.6,-HW),(25.4,-HW),(25.4,HW),(22.6,HW)],)
        for p in prof: ow+=[mesh(V-O,f'density="{PLA}" contype="2" conaffinity="{(5,7)[i]}"') for V in ringp(cz,p,0,360,6.)]
        for q in paddles(i).decompose(): ow.append(mesh(tm(q).vertices-O,f'density="{PLA}" contype="2" conaffinity="{(5,7)[i]}"'))
        T,bad=tooth_pieces(i,swell); info.append(bad); og+=[mesh(V,f'density="{PLA}" contype="{(32,64)[i]}" conaffinity="{(64,32)[i]}"') for V in T]
        og+=[mesh(V-np.array([UX,0,0]),f'density="{PLA}" contype="0" conaffinity="0"') for V in ringp(0,[(27.2,GY),(28.9,GY),(28.9,GY+5),(27.2,GY+5)],0,360,12.)]      # gear rim, weight only
        o+=[cy(-14.8,-9.,5.5),cy(-12,-9,3.5,0,22,0),cy(-26,-12,3.,0,22,0),f'<geom type="box" size="3.5 1.5 11" pos="0 -10.5 11" density="{PLA}" contype="0" conaffinity="0"/>'] if i==0 else [cy(-13.4,-8.6,5.)]
        W.append(f'<body name="w{i}" pos="{UX} 0 {cz}"><freejoint/>{"".join(o)}'+''.join(f'<body name="{n}{i}"><joint axis="0 1 0" limited="true" range="{-max(PLAY,.05)} {max(PLAY,.05)}" solreflimit=".001 1" solimplimit=".95 .99 .01" damping="20"/>{"".join(u)}</body>' for n,u in(('wheel',ow),('gear',og)))+'</body>')
    for i in range(NB): W.append(f'<body name="b{i}" pos="{300+20*i} 0 0" gravcomp="1"><freejoint/><geom type="sphere" size="4" density="{rho}" condim="6" friction="{mu} .05 {crr*4}" contype="4" conaffinity="7"/></body>')
    xml=f'<mujoco><compiler angle="degree"/><option timestep="1e-4" gravity="{g[0]} {g[1]} {g[2]}" integrator="implicitfast" cone="elliptic" impratio="5"/><size memory="200M"/><default><geom friction="{mu} .005 .0001" solref=".0006 1" solimp=".95 .99 .01"/></default><asset>{"".join(X)}</asset><worldbody>{"".join(W)}</worldbody></mujoco>'
    return mujoco.MjModel.from_xml_string(xml),info
DUMP=[]; NB=6; PLAY=float(os.environ.get('PLAY',2.1))      # free twist of each gear and wheel on its flats, degrees either way
def run(a):
    name,rho,mu,crr,tx,ty,rpm,swell,jr,hy,cap,tmax=a; t_=time.time(); m,info=model(rho,mu,crr,tx,ty,swell,jr,0); d=mujoco.MjData(m); w=2*np.pi*rpm/60
    bid=lambda n:m.body(n).id; q=lambda n:m.jnt_qposadr[m.body(n).jntadr[0]]; v=lambda n:m.jnt_dofadr[m.body(n).jntadr[0]]; D,C=bid('w0'),bid('w1'); ba=[q(f'b{i}') for i in range(NB)]; bv=[v(f'b{i}') for i in range(NB)]
    th=tc=F=0.; Fs=[];seg=[];lean=[0,0]; ndr=[]; nxt=0; tin={}; st={}; dep=0; jam=None; last=0.; k=0; x0=-2.; evt=0.; ev=[]
    while d.time<tmax:
        R=d.xmat[D].reshape(3,3); ax=-R[:,1]; om=ax@d.cvel[D][:3]; F=np.clip(F+(w*min(1,d.time/.3)-om)*4e2,-cap,cap)      # + = counter-clockwise from the front
        h=R@np.array([0,hy,22.]); f=np.cross(ax,R@np.array([0,0,1.]))*F; d.xfrc_applied[D][:3]=f; d.xfrc_applied[D][3:]=np.cross(d.xpos[D]+h-d.xipos[D],f)
        mujoco.mj_step(m,d); k+=1; th+=om*1e-4; tc+=(-(d.xmat[C].reshape(3,3)[:,1])@d.cvel[C][:3])*1e-4
        if k%20: continue
        if d.time>.5: Fs.append(F*1e-6); seg.append(th+tc); lean=[max(l,np.degrees(np.arccos(min(1,abs(d.xmat[b].reshape(3,3)[1,1]))))) for l,b in zip(lean,(D,C))]
        if abs(F)>.7e6 and d.time>evt+.15:
            evt=d.time; L=[]
            for i in range(d.ncon): z=np.zeros(6); mujoco.mj_contactForce(m,d,i,z); g=d.contact.geom[i]; L.append((round(z[0]/1e6,2),m.body(m.geom_bodyid[g[0]]).name,m.body(m.geom_bodyid[g[1]]).name,d.contact.pos[i].round(1).tolist()))
            ev.append((round(d.time,2),round(F*1e-6,2),[l for l in sorted(L,key=lambda l:-l[0]) if l[2][0]=='b' or l[1][:1]=='b'][:4]))
        if k%2000==0 and d.ncon: dep=min(dep,d.contact.dist.min())
        if nxt<NB and d.time>.6+1.9*nxt: i=nxt; d.qpos[ba[i]:ba[i]+3]=[x0,0,zin(x0)+.3]; d.qvel[bv[i]:bv[i]+6]=0; m.body_gravcomp[bid(f'b{i}')]=0; tin[i]=d.time; st[i]=0; nxt+=1
        for i in tin:
            if st[i] in(4,9): continue
            p=d.qpos[ba[i]:ba[i]+3]; DUMP.append(p.copy()); r1=np.hypot(p[0]-UX,p[2]-C1); r2=np.hypot(p[0]-UX,p[2]-C2)
            if st[i]==0 and r1<31 and p[2]>50: st[i]=1
            if st[i]==1 and r2<31 and p[2]>82 and p[0]<UX: st[i]=2
            done=p[0]>-24 and p[2]>110; bad=p[2]<12 or abs(p[1])>9
            if bad: ev.append((round(d.time,2),'DROP',i,p.round(1).tolist()))
            if done or bad: st[i]=4 if done and not bad else 9; d.qpos[ba[i]]=600+20*i; d.qvel[bv[i]:bv[i]+6]=0; m.body_gravcomp[bid(f'b{i}')]=1
        if len(st)==NB and all(s in(4,9) for s in st.values()): break
        if k%10000==0:
            if d.time>2 and th-last<.25*w:
                jam=d.time; L=[]; nm=lambda g:(m.body(m.geom_bodyid[g]).name or 'frame')+' %d r%.1f'%(m.geom_contype[g],m.geom_size[g][0])
                for i in range(d.ncon): c=np.zeros(6); mujoco.mj_contactForce(m,d,i,c); g=d.contact.geom[i]; L.append((c[0]/1e6,nm(g[0]),nm(g[1]),d.contact.pos[i].round(1).tolist()))
                print(name,'at the jam:',*['%.2f N %s'%(l[0],l[1:]) for l in sorted(L,key=lambda l:-l[0])[:12]],sep='\n  ',flush=True); break
            last=th
    [print('   ',e) for e in ev[:14]]
    s=np.degrees(np.array(seg)); S=list(st.values()); return '%-28s fed %d, on wheel 1 %d, handed over %d, out %d, dropped %d | crank %.2f turns, wheel 2 %.2f, lag %.2f..%.2f deg | handle push mean %.4f, 99%% %.4f, max %.4f N | lean %.2f %.2f deg | sinks in %.3f mm%s | sim %.1f s took %.0f s, tooth hull error %s'%(name,nxt,sum(x in(1,2,4) for x in S),sum(x in(2,4) for x in S),S.count(4),S.count(9),th/2/np.pi,-tc/2/np.pi,s.min(),s.max(),np.mean(np.abs(Fs)),np.percentile(np.abs(Fs),99),np.max(np.abs(Fs)),*lean,-dep,' JAMMED at %.1f s'%jam if jam else '',d.time,time.time()-t_,np.round(info,3).tolist())
S_,P_=7.8e-3,1.24e-3; f=lambda n,mu=.3,sw=0.,tx=0,ty=0,rho=S_,hy=-19.,jr=2.65,T=34.:(n,rho,mu,.055,tx,ty,3.78,sw,jr,hy,5e6,T)
J=dict(level=f('steel, friction .3'),rough=f('steel, friction .5',.5),fat=f('steel, teeth .05 fat',.3,.05),fatr=f('steel, .05 fat, friction .5',.5,.05),tip=f('.5, fat, push at handle tip',.5,.05,hy=-26.),tight=f('.5, fat, holes .1 tighter',.5,.05,jr=2.55),up=f('steel, tilt +1/+1',.5,0.,1,1),down=f('steel, tilt -1/-1',.5,0.,-1,-1),pla=f('PLA balls, friction .3',.3,0.,0,0,P_))
if __name__=='__main__':
    if sys.argv[1]=='try': print(run(J[sys.argv[2]][:-1]+(float(sys.argv[3]),)))
    else:
        for n in sys.argv[1:]: print(run(J[n]),flush=True)
        if os.environ.get('DUMP'): np.save(os.environ['DUMP'],np.array(DUMP))
