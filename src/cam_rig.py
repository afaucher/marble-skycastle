"""Test 5: six moving steps on a real camshaft, turned through the leaning gear pair. Local frame: x up the 22 degree lane, camshaft axis = x axis.
Everything a ball or a step touches is kept as a list of convex pieces, so the simulation uses exactly the printed shapes."""
import sys; from gears import *
N,P,RC,E,PH0,DPH,A=6,9.,8.5,5.,-46.4,75.,22.; BO=4.2; SK=20.374+.3; GX=-16.5; ZW=-22.; T0,T1=4.2,26.2      # SK: 0.3 wider than ideal, because the push on the crank squeezes the loose shafts together. T0..T1: the crank shaft's bearing; a short one tilts and locks when the handle is pushed
SA,CA=np.sin(np.radians(A)),np.cos(np.radians(A)); tz=lambda x,h=ZW:(h-x*SA)/CA      # height of the table under local x
hul=lambda p:M.hull_points(np.array(p,float)); yz_=lambda Q,x0,x1:M.extrude((lambda c:c if c.area()>0 else CS([Q[::-1]]))(CS([Q])),x1-x0).transform([[0,0,1,x0],[1,0,0,0],[0,1,0,0]])
def step():      # foot on z=0, castle's shape; the foot is 3.2 wide so the hubs between the cams clear it
    b=[hul([(x,y,z) for y in(-4,4) for x,z in((-1.6,.7),(1.6,.7),(-4.25,3.35),(4.25,3.35),(-4.25,16.46),(4.25,11.55))]),box(-1.6,1.6,-4,4,0,.8)]      # 45 degree underside: prints cleanly and still clears the hubs
    for s in(-1,1): b+=[box(-1.2,1.2,*sorted((s*4.65,s*5.9)),3.6,16.2)+hul([(x,s*y,z) for x in(-1.2,1.2) for y,z in((4.65,2.35),(4.65,3.7),(5.9,3.6),(5.9,3.7))]),hul([(x,s*y,z) for x in(-1.2,1.2) for y,z in((3.9,1.6),(4.7,2.4),(3.9,12.9),(4.7,12.9))])]
    return b
Y0,Y1,YB,ZR,ZT=4.6,6.15,7.35,14.3,30.3; XE,XX=-4.6,(N-1)*P+4.6; LN=np.tan(np.radians(28))
cin=lambda x:25.5+(XE-x)*LN; cex=lambda x:27.5-(x-XX)*LN      # ball centre on the way in and out: 6 degrees downhill in the room
def lane():
    o=[]; e=[-7.6]+[i*P for i in range(N)]+[XX+3.]
    for s in(-1,1):
        o.append(box(-17.5,XX+15,*sorted((s*Y1,s*YB)),ZR,ZT))
        for i in range(N+1): o.append(box(-17.5 if i==0 else e[i]+1.45,XX+15 if i==N else e[i+1]-1.45,*sorted((s*Y0,s*(Y1+.1))),ZR,ZT))
        for a,b,c in((-17.5,XE,cin),(XX,XX+15,cex)): o.append(hul([(x,s*y,max(c(x)+z,7.)) for x in(a,b) for y,z in((.7,-4.95),(.7,-7.),(Y0+.2,-.85),(Y0+.2,-10.9))]))      # 45 degree groove, open in the middle
    o.append(box(-17.5,-16.3,-YB,YB,ZR,ZT)); return o
def frame():
    f=add(lane()); hole=lambda r:CS.circle(r,64)+CS([[(-r*.7071,-r*.7071),(r*.7071,-r*.7071),(.7,-r*1.4142+.7),(-.7,-r*1.4142+.7)][::-1]])
    W=lambda q,a,b:yz_(q,a,b)
    lo=W([(-YB,ZR+4),(YB,ZR+4),(YB,ZR),(29.,-7.4),(29.,-12),(19.,-30),(-19.,-30),(-YB-1,2)],-11.6,-7.6)-W([(-5.,-9.5),(5.,-9.5),(12.,-31),(-12.,-31)],-20,0)
    hi=W([(-YB,ZR+4),(YB,ZR+4),(YB+1,2),(19.,-60),(-19.,-60),(-YB-1,2)],XX+.05,XX+4)-W([(-4.5,-9.5),(4.5,-9.5),(14.,-61),(-14.,-61)],0,90)
    d=np.array([CA,0,-SA]); c=np.array([GX,SK,0.]); R=[0,A,0]; tube=lambda q,a,b:M.extrude(q,b-a).transform([[0,0,1,a],[1,0,0,0],[0,1,0,0]]).rotate(R).translate(c.tolist())
    lo-=tube(CS.circle(11.8,64),-3.6,3.6); f+=lo+hi+tube(CS.hull(CS.circle(6.2,64)+CS.square([.8,.1]).translate([-.4,8.3])),T0,T1)+yz_([(7.2,16.),(20.2,-3.),(21.6,-2.2),(7.2,18.6)],-11.6,8.); f=f.trim_by_plane([0,0,-1],-ZT); f-=tube(hole(4.45),-9,T1+9)+tube(CS.circle(11.8,64),-3.6,3.6)
    f-=add([M.extrude(hole(4.45),4+9).transform([[0,0,1,a],[1,0,0,0],[0,1,0,0]]) for a in(-16.,XX-4)])
    f-=box(-60,90,-60,60,-90,ZW-0.).trim_by_plane([0,0,1],-200).translate([0,0,0]) if 0 else M.cube([300,200,100]).translate([-150,-100,-100]).rotate([0,0,0]).translate([0,0,ZW]).rotate([0,A,0])
    for i in range(N-1): 
        for s in(-1,1): f-=hul([(i*P+4.5+x,s*y,z) for y in(4,8) for x,z in((-1.6,18.5),(1.6,18.5),(-1.6,26),(1.6,26),(0,17))])      # small windows, to see the steps
    return f
def dcs(g=0.): return CS.circle(2.5+g,64)^CS([[(-9,-1.6-g),(9,-1.6-g),(9,2.2+g),(-9,2.2+g)]])      # two unequal flats: a cam goes on one way only
GRIP,EASY=.15,.20      # measured on the fits plate: .15 slides on with a friction fit, .20 is free
def ax(q,x0,x1): return M.extrude(q,x1-x0).transform([[0,0,1,x0],[1,0,0,0],[0,1,0,0]])
def bore_(x0,x1,a,b): return ax(dcs(EASY),x0,x1)-ax(CS.circle(9.,32)-dcs(GRIP),a,b)      # free along its length, gripping only from a to b
HX=XX+4.75; CL1=HX+4.1; CL2=T1+.4+4.35      # last cam's hub stops where the hex collar starts; clips sit just past the hex collars
def cam(i): 
    p=np.radians(PH0+DPH*i); m=ax(CS.circle(RC,160).translate([float(E*np.cos(p)),float(E*np.sin(p))]),-2,2)+ax(CS.circle(BO,96),1.99,HX-i*P if i==N-1 else 6.95); m=m-bore_(-5,20,-2,2)
    a=p; q=[(float(E*np.cos(a)+(j-i/2)*2.*np.sin(a)+4.4*np.cos(a)),float(E*np.sin(a)-(j-i/2)*2.*np.cos(a)+4.4*np.sin(a))) for j in range(i+1)]
    return m-add([ax(CS.circle(.6,16).translate(list(c)),1.3,3) for c in q])
def pitchgear(sk): return spur(20,1.,9.,B_,-.42,-22.) if sk else spur(20,1.,6.,B_)
B_=.2
def camgear(): g=pitchgear(1).translate([0,0,-4.5]).rotate([0,90,0]); return g.translate([GX,0,0])+ax(CS.circle(BO,96),-12.01,-2.05)-bore_(-30,5,-12.01,-8.)
def drvgear(): g=pitchgear(0).translate([0,0,-3]).rotate([0,90,0]); return g+ax(CS.circle(BO,96),2.99,T1+.4)-bore_(-9,50,-3,1)      # own frame, axis = world x
def crank(): a=ax(CS.hull(CS.circle(5.5,48)+CS.circle(3.6,48).translate([0,11.])),-13.,-9.)+ax(CS.circle(3.,48).translate([0,11.]),-21,-12.9); return a-ax(dcs(GRIP),-30,9)
spacer=lambda:ax(CS.circle(4.5,48),-8.95,-3.05)-ax(dcs(EASY),-30,9)
collar=lambda x0:ax(CS.circle(6.2,6),x0,x0+4)-ax(dcs(GRIP),x0-5,x0+9)
def shaft_(x0,cl):      # head at the low end, notch for a clip at the other: nothing relies on friction to stay in
    m=ax(dcs(),x0,cl+4.)+(ax(CS.square([9.,3.8]).translate([-4.5,-1.6]),x0-2.,x0)); n=ax(CS.square([20,20]).translate([-10,-10])-CS.square([3.4,20]).translate([-1.7,-10]),cl-.07,cl+1.83); return m-n
def shafts(): return shaft_(-21.05,CL1),shaft_(-13.05,CL2)
def clip(x0=0.):      # the motor test's C-clip, for this shaft's 3.4 x 3.8 notch
    c=CS.circle(4.4,64)-CS.square([3.56,4.02]).translate([-1.78,-1.68]); 
    for q in(-1.78,1.2): c-=CS.square([.58,2.85]).translate([q,-2.85])
    return ax(c-CS([[(-1.55,2.2),(1.55,2.2),(1.55,2.95),(2.7,5.2),(-2.7,5.2),(-1.55,2.95)]]),x0,x0+1.76)
drvpose=lambda m,q=0.:m.rotate([float(q),0,0]).rotate([0,A,0]).translate([GX,SK,0])
if __name__=='__main__':
    F=frame(); S=[add(step())]*N; G=camgear(); D=drvgear(); C=[cam(i).translate([i*P,0,0]) for i in range(N)]; K=crank(); s1,s2=shafts(); c1=collar(HX); c2=collar(T1+.7)
    import itertools; D_=dict(gear=G,s1=s1,hex1=c1,clip1=clip(CL1),**{'cam%d'%(i+1):m for i,m in enumerate(C)}); E_=dict(gear=D,crank=K,spacer=spacer(),s2=s2,hex2=c2,clip2=clip(CL2))
    for q in(D_,E_): print('parts on one shaft that collide:',[(a,b,round((q[a]^q[b]).volume(),2)) for a,b in itertools.combinations(q,2) if (q[a]^q[b]).volume()>1e-3])
    print('frame pieces',len(F.decompose()),[round(q.volume(),1) for q in F.decompose()],np.round(F.bounding_box(),1).tolist(),'cm3 %.1f'%(F.volume()/1000)); print('upper wall',XX+.05,XX+4,'collar from',XX+4.75,'last cam hub ends',(N-1)*P+13.4)
    turn=add(C)+s1+G+c1+clip(CL1); w=[];st=[]
    ph=0.
    for t in range(0,360,15):
        T=turn.rotate([-float(t),0,0]); lift=[RC+E*np.sin(np.radians(PH0+DPH*i-t)) for i in range(N)]; Q=[S[i].translate([i*P,0,float(l)]) for i,l in enumerate(lift)]; w.append(((T^F).volume(),(add(Q)^F).volume(),(add(Q)^(T-add([]) if 0 else T)).volume(),sum((a^b).volume() for a,b in zip(Q,Q[1:])),T.min_gap(F,2.),add(Q).min_gap(F,2.)))
    w=np.array(w); print('worst pairs',[(i,j,round((Q[i]^cam(j).translate([j*P,0,0]).rotate([-345.,0,0])).volume(),2)) for i in range(N) for j in range(N) if (Q[i]^cam(j).translate([j*P,0,0]).rotate([-345.,0,0])).volume()>.01],[(i,round((q^F).volume(),2),np.round((q^F).bounding_box(),2).tolist()) for i,q in enumerate(Q) if (q^F).volume()>.01],[round((q^m).volume(),2) for q in Q for m in(s1,G,c1)]); print('turn 360: camshaft/frame %.3f steps/frame %.3f steps/cams %.3f step/step %.3f | min gap shaft-frame %.2f steps-frame %.2f'%(*w[:,:4].max(0),*w[:,4:].min(0)))
    # leaning pair, every third of a tooth
    best=None
    for q0 in np.arange(0,18,.5):
        v=max((G.rotate([-float(t),0,0])^drvpose(D,t+q0)).volume() for t in(0,6,12)); best=min(best or (9e9,0),(v,q0))
    print('leaning gears: overlap %.4f at phase %.1f'%best); q0=best[1]
    dr=D+K+s2+c2+spacer()+clip(CL2); v=[(drvpose(dr,t+q0)^F).volume() for t in range(0,360,20)]; print('drive shaft and crank against frame %.3f, table: lowest point %.1f above'%(max(v),min(M.rotate(drvpose(dr,t),[0,-A,0]).bounding_box()[2] for t in range(0,360,30))-ZW),'cams above table %.1f'%(min(turn.rotate([float(t),0,0]).rotate([0,-A,0]).bounding_box()[2] for t in range(0,360,30))-ZW),'crank to camshaft gear %.3f'%max((drvpose(K+s2,t)^turn).volume() for t in range(0,360,20)))
    com=None; t=tm(F.rotate([0,-A,0])); cm=t.center_mass; fe=t.vertices[t.vertices[:,2]<ZW+.05]; print('stands on x %.0f..%.0f y %.0f..%.0f, balance point %s'%(fe[:,0].min(),fe[:,0].max(),fe[:,1].min(),fe[:,1].max(),cm.round(1)))
    def lay(m,x,y): b=m.bounding_box(); return m.translate([x-b[0],y-b[1],-b[2]])
    Fp=lay(F.rotate([180,0,0]),0,0); up=lambda m:m.rotate([0,-90,0]); dn=lambda m:m.rotate([0,90,0]); pl=[]
    for i in range(N): pl+=[lay(up(cam(i)),i*20,0),lay(S[i],i*13,38)]
    pl+=[lay(up(G),0,55),lay(up(D),27,55),lay(up(K),54,55) if 0 else lay(dn(K),54,55),lay(up(c1),80,42),lay(up(c2),96,42),lay(up(spacer()),112,42),lay(s1.rotate([0,0,0]),0,82),lay(s2,0,92)]+[lay(up(clip()),55+i*11,93) for i in range(4)]
    Pp=add(pl); print('small parts pieces',len(Pp.decompose()),'expected',N*2+12)
    for n,m in(('cam_frame',Fp),('cam_parts',Pp)):
        t=tm(m); nz=t.face_normals[:,2]; c=t.triangles_center[:,2]; k=(nz<-.8)&(c>.3); print(n,t.extents.round(1),'closed',t.is_watertight,'cm3 %.1f'%(t.volume/1000),'flat undersides',[(np.round(t.triangles_center[j]).astype(int).tolist(),round(t.area_faces[j],1)) for j in np.where(k)[0] if t.area_faces[j]>3][:14]); t.export(f'../testpiece/{n}.stl')
    fx=add([lay(up(cam(N-1)),0,0),lay(s1,22,0),lay(s2,22,12)]+[lay(up(clip()),76+i*11,12) for i in range(4)]); t=tm(fx); t.export('../testpiece/cam_fix.stl'); print('cam_fix',t.extents.round(1),t.is_watertight,'pieces',len(fx.decompose()),'cm3 %.1f'%(fx.volume()/1000))
