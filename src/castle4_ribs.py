"""Stone-viaduct style on the machine's real routes (reference picture style). mm."""
from style import *
from stairarm import vee,yz
from arch import railsx
import fast_simplification as fs, time
t0=time.time(); T_=dict(np.load('../out/tracks2.npz')); h=open('../pub/index.html').read(); D=json.load(open('../out/mach.json')); FULL=json.load(open('../out/mach_full.json'))
UX,UC=-72.,[44.,104.,164.]; INC=np.radians(22); XL,XR,ZT,DZ=64.,100.,181.,31.; FL=0.; BF=-38.; BX=(-126,128,-77,69); P=[]
def put(name,mat,m,tol=0):
    t=tm(m); V,F=t.vertices,t.faces
    if tol: V,F=fs.simplify(V.astype('f4'),F.astype('i4'),target_reduction=tol)
    P.append(dict(n=name,m=mat,v=base64.b64encode((np.asarray(V)*100).round().astype('<i2').tobytes()).decode(),f=base64.b64encode(np.asarray(F).astype('<u4').tobytes()).decode())); print(name,len(F),'%.0fs'%(time.time()-t0),flush=True)
def rarch(a,zs,zb,x=0,g=0.,n=20): t=np.linspace(0,np.pi,n); return CS([[(x+a+g,zb)]+[(x+(a+g)*np.cos(q),zs+(a+g)*np.sin(q)) for q in t]+[(x-a-g,zb)]])
def sweep(c,r,n=10,skip=(0,0)): p=c[skip[0]:len(c)-skip[1]]; return add([M.batch_hull([M.sphere(r,n).translate(list(map(float,q))) for q in(u,v)]) for u,v in zip(p[:-4:4],p[4::4])])
keepout=add([sweep(c,5.15) for c in T_.values()])
# ---- clearance envelopes of the real moving parts (envelope.py), plus pockets for bought parts
import pickle; EV=pickle.load(open('../out/env.pkl','rb')); ST_=EV.pop('_static'); EV={k:M(Mesh(np.asarray(v,'f4'),np.asarray(f,'u4'))) for k,(v,f) in EV.items()}
print({k:v.status().name for k,v in EV.items()}); EV['bought parts']=add([box(a[0]-.3,b[0]+.3,a[1]-.3,b[1]+.3,a[2]-.3,b[2]+.3) for a,b in ST_ if min(b-a)>.5 and max(b-a)>27]); 
def bpath(p):      # where simulated balls really go, not just the nominal route
    q=np.array(p)[:,1:4]; k=[q[0]]
    for v in q[1:]:
        if np.linalg.norm(v-k[-1])>.8: k.append(v)
    return add([M.batch_hull([M.sphere(4.45,14).translate(u.tolist()),M.sphere(4.45,14).translate(v.tolist())]) for u,v in zip(k[:-1],k[1:]) if np.linalg.norm(u-v)<25])
EV['red balls']=bpath(D['A']['p']); EV['blue balls']=bpath(D['B']['p'])
mech=add(list(EV.values())); gears=EV['base gears']+EV['bought parts']
inc=lambda m:m.rotate([0,-22,0]).translate([-78,-57,11.2])
def clear(name,m,small=25,skip=()):
    rep={k:round((m^e).volume(),1) for k,e in EV.items() if k not in skip}; print('  cut from',name,{k:v for k,v in rep.items() if v>.05}); m=m-add([e for k,e in EV.items() if k not in skip]); return add([q for q in m.decompose() if q.volume()>small])
# ---- decks with pierced balustrades
def ext(c,a,b):
    u=(c[0]-c[2]); u/=np.linalg.norm(u); v=(c[-1]-c[-3]); v/=np.linalg.norm(v); return np.r_[[c[0]+u*a],c,[c[-1]+v*b]] if a and b else np.r_[[c[0]+u*a],c] if a else np.r_[c,[c[-1]+v*b]] if b else c
def run(k,trim=(0,0),walls=0):
    c=T_[k] if isinstance(k,str) else k; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c[:,:2],axis=0),axis=1))]; a,b=trim[0],s[-1]-trim[1]; f=-4.5; n=int((b-a)//3.7); p=(b-a)/n; e=p/2+.35; at=lambda q:np.array([np.interp(q,s,c[:,j]) for j in range(3)])
    m=(M() if walls else vee(-e,e,4.7,1.3))+add([box(-e,e,min(q*4.7,q*6),max(q*4.7,q*6),-4.6 if walls else -1.7,2.4) for q in(-1,1)])-M.extrude(rarch(1.15,.3,-1.0,n=7),30).rotate([90,0,0]).translate([0,15,0])+add([box(-e,e,min(q*4.7,q*6.4),max(q*4.7,q*6.4),2.2,3.) for q in(-1,1)])
    out=[]
    for i in range(n):
        q=a+(i+.5)*p; u,v=at(q-p/2),at(q+p/2); d=v-u; h_=np.hypot(d[0],d[1]); cx,sx=d[0]/h_,d[1]/h_; o=at(q); d0,d1=at(max(q-p,s[0]+.01))-at(max(q-2*p,s[0])),at(min(q+2*p,s[-1]))-at(min(q+p,s[-1]-.01)); bend=max(abs(np.angle(complex(*w[:2])/complex(d[0],d[1]))) for w in(u-at(max(q-1.5*p,s[0]-1)) if q-p>s[0] else d,at(min(q+1.5*p,s[-1]+1))-v if q+p<s[-1] else d)); k_=1+min(6.6*np.tan(min(bend,1)/2)*2/p,1.2)
        out.append(m.transform([[cx*k_,-sx,0,o[0]],[sx*k_,cx,0,o[1]],[d[2]/h_*k_,0,1,o[2]]]))
    return add(out)
def prongs(k,s0,s1,wide=0):      # stone fork that carries the ball on past the end of a trough, where a wheel or the screw needs the middle
    c=T_[k]; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c,axis=0),axis=1))]; s1=s[-1] if s1 is None else s1; s0=s[-1]+s0 if s0<0 else s0; w=np.where((s>=s0)&(s<=s1))[0]; w=np.unique(np.r_[w[::3],w[-1]]); out=[]
    lr=railsx(k,c)
    if wide: g=4.; d=lr[0]-lr[1]; d[:,2]=0; d/=np.linalg.norm(d,axis=1)[:,None]; lr=[c+q*d*g-[0,0,3.] for q in(1,-1)]
    for r in lr:
        o=r-c; o[:,2]=0; o/=np.linalg.norm(o,axis=1)[:,None]
        b=[M.sphere(1.,10).translate(r[i].tolist())+M.sphere(1.,10).translate((r[i]+o[i]*1.6+[0,0,-1.6]).tolist()) for i in w]; out+=[M.batch_hull([u,v]) for u,v in zip(b,b[1:])]
    return add(out)
FORK=[prongs('p0',0,29),prongs('p1',3.4,9,1),prongs('p2',-8,None),prongs('ret',-14,None)]
L_=lambda k:np.linalg.norm(np.diff(T_[k][:,:2],axis=0),axis=1).sum()
decks=[run('p0',(27,2.2))+run(ext(T_['p0'],5,0),(0,L_('p0')+5-27.6),1),run(ext(T_['p1'],0,6.5),(6,0))+run('p1',(1.5,L_('p1')-6.6),1),run('p2',(1,6)),run('ret',(0,12))]
for n,k,d in zip(['high bridge','viaduct','spiral road','return bridge'],T_ if 0 else ['p0','p1','p2','ret'],decks):
    o=add([sweep(c,5.1) for kk,c in T_.items() if kk!=k]); x=d^o; print('   other balls hit this deck: %.1f mm3'%x.volume()); c_=T_[k]; d-=add([M.batch_hull([M.sphere(4.05,20).translate(u.tolist()),M.sphere(4.05,20).translate(v.tolist())]) for u,v in zip(c_,c_[1:])]); d=clear(n,d-o if x.volume()>0 else d,skip=('red balls' if k in('p0','ret') else 'blue balls','arms' if k=='p0' else '')); put(n,'stone',d); print('   deck pieces',[(round(q.volume()),np.round(q.bounding_box()).astype(int).tolist()) for q in d.decompose()])
# ---- tall slim columns that stand beside the stacked decks and carry every level they pass
al=np.concatenate([np.c_[c,np.full(len(c),i)] for i,c in enumerate([T_[k] for k in('p0','p1','p2','ret')])]); pts=[]
for i,k in enumerate(('p0','p1','p2','ret')):
    c=T_[k]; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c,axis=0),axis=1))]; t=np.gradient(c[:,:2],axis=0); t/=np.linalg.norm(t,axis=1)[:,None]
    for q in np.arange(8,s[-1]-6,6): j=np.searchsorted(s,q); pts.append((*c[j],-t[j,1],t[j,0]))
pts=np.array(pts); cov=np.zeros(len(pts),bool); X0,X1,Y0,Y1=-126,128,-76,68; cand=[]; R2=8.5
own=lambda x,y:(np.hypot(x,y)<30) or (54<x<110 and -20<y<25) or (-88<x<120 and -78<y<-40)
for x,y,z,nx,ny in pts:
    for sd in(-1,1):
        u,v=x+sd*R2*nx,y+sd*R2*ny
        if not(X0+3<u<X1-3 and Y0+3<v<Y1-3) or own(u,v): continue
        d=np.hypot(al[:,0]-u,al[:,1]-v); top=z; 
        if (d[(al[:,2]<top+4)]<8.1).any(): continue
        near=np.where((np.hypot(pts[:,0]-u,pts[:,1]-v)<21)&(pts[:,2]<=top+1))[0]; cand.append((u,v,top,near,np.hypot(pts[near,0]-u,pts[near,1]-v)<R2+1.2))
def rocktop(u,v):      # rock height under a pillar beside the spiral road, 0 = stands on the deck
    if not(u>70 and v>10 or u>105 and v>-30): return 0
    w=T_['p2']; w=w[np.hypot(w[:,0]-u,w[:,1]-v)<20]; return float(np.clip(w[:,2].min()-17,14,40)) if len(w) else 0
colm=lambda u,v,top:add([box(u-1.9,u+1.9,v-1.9,v+1.9,max(FL,rocktop(u,v)-6),top-1.),box(u-3.2,u+3.2,v-3.2,v+3.2,max(FL,rocktop(u,v)-6),rocktop(u,v)+3.5),box(u-2.6,u+2.6,v-2.6,v+2.6,rocktop(u,v),rocktop(u,v)+5),box(u-2.5,u+2.5,v-2.5,v+2.5,top-3.6,top-2.2)])
cols=[]; CP=[]
for _ in range(60):
    best=max(cand,key=lambda c:(~cov[c[3]]).sum()*1. -60*any(np.hypot(c[0]-a,c[1]-b)<13 for a,b,_ in CP),default=None)
    if best is None or (~cov[best[3]]).sum()<4: break
    cand=[c for c in cand if c is not best]; u,v,top,near,tch=best; m=colm(u,v,top)
    if (m^mech).volume()>.5: continue
    cov[near]=True; CP.append((u,v,top)); br=[]; done=[]
    for j in near[tch]:
        x,y,z=pts[j,:3]
        if any(abs(z-w)<6 for w in done): continue
        done.append(z); L=np.hypot(x-u,y-v)-1; q=np.linspace(0,np.pi/2,8); prof=[(0,-3)]+[(0,-14)]+[(L-(L-1.8)*np.cos(w),-14+10.8*np.sin(w)) for w in q]+[(L,-3)]
        e=M.extrude(CS([prof if CS([prof]).area()>0 else prof[::-1]]),2.6).translate([0,0,-1.3]).rotate([90,0,0]); br.append(e.rotate([0,0,float(np.degrees(np.arctan2(y-v,x-u)))]).translate([u,v,z-2.9]))
    cols.append((m+add(br))-keepout)
cols=clear('columns',add(cols)); put('columns','stone',cols)
# vaulted gallery: wherever the spiral road runs under itself, piers on both rails and crossing ribs carry the road above
w=T_['p2']; sl=np.r_[0,np.cumsum(np.linalg.norm(np.diff(w[:,:2],axis=0),axis=1))]; tn=np.gradient(w[:,:2],axis=0); tn/=np.linalg.norm(tn,axis=1)[:,None]
W_=lambda q:np.array([np.interp(q,sl,w[:,j]) for j in range(3)]); Nn=lambda q:(lambda j:np.array([-tn[j,1],tn[j,0],0.]))(min(np.searchsorted(sl,q),len(sl)-1))
def over(q):
    p=W_(q); up=w[(sl<q-120)&(w[:,2]>p[2]+10)]
    if not len(up): return None
    d=np.hypot(up[:,0]-p[0],up[:,1]-p[1]); near=up[d<5.5]
    if not len(near): return None
    lv=near[:,2].min(); g_=near[near[:,2]<lv+4]; return g_[np.hypot(g_[:,0]-p[0],g_[:,1]-p[1]).argmin()]
def tube(P,r): P=np.asarray(P); return add([M.batch_hull([M.sphere(r,10).translate(a.tolist()),M.sphere(r,10).translate(b.tolist())]) for a,b in zip(P,P[1:])])
nodes=[(q,over(q)) for q in np.arange(sl[-1]*0+122,sl[-1]-8,13.6)]; va=[]; bays=0
sp=lambda z,h:z+min(3.2+.42*(h-14),8)
def rib(A,B,zc,n=9): t=np.linspace(0,1,n); t=.5-.5*np.cos(np.pi*t); z0=A[2]*(1-t)+B[2]*t; return np.c_[A[0]*(1-t)+B[0]*t,A[1]*(1-t)+B[1]*t,z0+(zc-z0)*np.sqrt(np.clip(1-(2*t-1)**2,0,1))]
pier={}
for i,(q,o) in enumerate(nodes):
    if o is None: continue
    p,n_=W_(q),Nn(q); h=o[2]-p[2]; no=np.array([n_[0],n_[1],0])
    for sd in(-1,1):
        f_=p+no*5.9*sd; t_=o+no*5.7*sd; zs=sp(p[2],h); pier[i,sd]=(np.r_[f_[:2],zs],o,h,p)
        ring=lambda c,r,z0,z1:M.cylinder(z1-z0,r,r,12).translate([float(c[0]),float(c[1]),float(z0)])
        va+=[M.batch_hull([ring(f_,1.05,p[2]+1.5,p[2]+1.7),ring(t_,1.05,o[2]-1.2,o[2]-1.)]),ring(f_,1.45,p[2]+2.4,p[2]+4.2),ring(f_+(t_-f_)*((zs-p[2])/h),1.45,zs-.9,zs+.3)]
    va.append(tube(rib(pier[i,-1][0],pier[i,1][0],o[2]-6.3),.85))
for i in range(len(nodes)-1):
    if (i,1) not in pier or (i+1,1) not in pier or abs(pier[i,1][2]-pier[i+1,1][2])>7: continue
    o=over((nodes[i][0]+nodes[i+1][0])/2)
    if o is None: continue
    bays+=1; zc=o[2]-6.3
    for sd in(-1,1): va+=[tube(rib(pier[i,sd][0],pier[i+1,-sd][0],zc),.85),tube(rib(pier[i,sd][0],pier[i+1,sd][0],o[2]-2.6),.8)]
    c_=W_((nodes[i][0]+nodes[i+1][0])/2); va.append(M.sphere(1.7,14).scale([1,1,.55]).translate([float(c_[0]),float(c_[1]),float(zc-.1)]))
vault=clear('vaults',add(va)-add([sweep(c,4.85) for c in T_.values()]),8); print('vault bays',bays); put('vaults','stone',vault)

r_=np.hypot(pts[:,0],pts[:,1])<32; t_=(np.abs(pts[:,0]-82)<34)&(np.abs(pts[:,1])<31); un=~cov&~r_; print('columns',len(CP),'| support points',len(cov),'column',cov.sum(),'keep',(~cov&r_).sum(),'neither',un.sum()); print('  neither at',sorted({tuple((p[:3]/20).round().astype(int)*20) for p in pts[un]}))
# ---- keep: open arcaded drum round the screw, carrying the high bridge
def drum(r0,r1,z0,z1,n,a,zs,zb,ph=0): return cyl(r1,z0,z1,n=96)-cyl(r0,z0-1,z1+1,n=96)-add([M.extrude(rarch(a,zs,zb),60).rotate([90,0,90]).rotate([0,0,360*(i+ph)/n]) for i in range(n)])
K=[drum(18.2,20.4,z0,z1,8,5.6,z1-9.5,z0+(2.4 if j else -1),.0) for j,(z0,z1) in enumerate([(FL,26),(26,66),(66,108),(108,160)])]+[cyl(21.6,z-1.4,z,n=96)-cyl(18.2,0,300,n=96) for z in(26,66,108)]
K+=[cyl(20.4,157,162.5,25.5,n=96)-cyl(18.2,0,300,n=96),drum(22.6,25.5,162,179,16,2.9,171,164.5),cyl(26.6,178,181.5,n=96)-cyl(12,0,300),cyl(25.5,160.5,163,n=96)-cyl(18.2,0,300,n=96)]
rot=lambda m,a:m.rotate([0,0,float(a)])
K+=[cyl(28.4,181.4,183,n=96)-cyl(23.6,180,185,n=96)]+[rot(box(26.2,28.2,-1,1,178.6,181.6)+box(25.2,27.4,-1,1,176.8,178.8),a) for a in np.arange(0,360,15)]
K+=[rot(box(25.6,28.2,-2.3,2.3,182.8,187.4)+box(25.3,28.5,-2.6,2.6,187.2,188.1),a) for a in np.arange(7.5,360,15)]
K+=[turret(3.4,180,196,0,corbel=4,c=(9,9))[0].translate([27*np.cos(np.radians(a)),27*np.sin(np.radians(a)),0]) for a in(45,135,225,315)]
K+=[rot(box(12.2,24,-.35,.35,181.3,181.9),a) for a in np.arange(0,360,30)]+[cyl(r_+.4,181.3,181.9,n=96)-cyl(r_-.4,181,182,n=96) for r_ in(13.5,18.5)]
crossing=add([sweep(T_['p0'],6.6)+sweep(T_['p0']+[0,0,6],6.6)]); keep=clear('keep',(add(K[:-0 or None])-crossing.trim_by_plane([0,0,1],181.2))-keepout)
# ---- drawbridge tower: square shell, arms and ball drops visible through tall arches
def sq(x0,x1,y0,y1,z0,z1,w): return box(x0,x1,y0,y1,z0,z1)-box(x0+w,x1-w,y0+w,y1-w,z0-1,z1+1)
def bifora(A,zs,zb,u=0):
    a=A/2-.9; big_=rarch(A,zs,zb,x=u); li=rarch(a,zs-1,zb,x=u-A/2)+rarch(a,zs-1,zb,x=u+A/2); t=np.linspace(0,2*np.pi,28)[:-1]; r=A*.23
    return big_,li+CS([[(u+r*np.cos(q),zs+A*.63+r*np.sin(q)) for q in t]]),rarch(A,zs,zb,x=u,g=1.5)-rarch(A,zs,zb-5,x=u)
def wface(m2,d0,d1,x,s): m=M.extrude(m2,d1-d0).rotate([90,0,90]).translate([d0,0,0]); return (m if s>0 else m.mirror((1,0,0))).translate([x,0,0])      # d = distance out of a wall face at x, facing s
def winface(m,x,s,A,zs,zb,u=0,deep=5.,recess=1.): b,l,r=bifora(A,zs,zb,u); return m-wface(b,-recess,3,x,s)-wface(l,-deep,3,x,s)+wface(r,-.5,1.1,x,s)+wface(CS([[(u-A-2.4,zb-1.8),(u+A+2.4,zb-1.8),(u+A+2.4,zb),(u-A-2.4,zb)]]),-.5,1.7,x,s)
tw=sq(55,109,-16,24,112,212,3.2)-add([xz(rarch(14.5,z+1,max(z-11.5,113),x=82),-30,0) for z in(ZT,ZT-DZ,ZT-2*DZ)])-add([xz(rarch(3,z+3,z-8,x=x),20,30) for z in(134,165,196) for x in(66,82,98)])-add([xz(rarch(2.1,z+2,z-6,x=x),-30,0) for z in(140,171,201) for x in(61,103)])
tw-=add([M.extrude(rarch(10,ZT-DZ*i-1,ZT-DZ*i-19),40).rotate([90,0,90]).translate([20 if i%2==0 else 90,0,0]) for i in range(3)])     # each beam's tail swings out through its own side
tw+=add([box(x-2.2,x+2.2,y-2.2,y+2.2,FL,113) for x,y in((57,-14.6),(104,-17.8),(104,19.8))])+box(77.5,86.5,15.5,24,107,113)+box(77.5,86.5,9.6,16.4,FL,113)+(box(55,109,-16,24,109,113)-box(60,104,-10,18,0,200))+(box(53.6,110.4,-17.4,25.4,206,209)-box(58,106,-13,21,0,300))+M.batch_hull([box(55,109,-16,24,202,202.1),box(53.6,110.4,-17.4,25.4,206,206.1)])-box(58,106,-13,21,190,300)
tw+=add([m for y in((-17.4,-15),(23,25.4)) for m in merlons(60,104,*y,212,4,3,4)]+[m.rotate([0,0,90]).translate([x,0,0]) for x in(56,110.4) for m in merlons(-10,18,0,2.4,212,4,3,4)])+(box(53.6,110.4,-17.4,25.4,208.9,212)-box(56,108,-15,23,0,300))
tw+=add([xz(rarch(14.5,z+1,max(z-11.5,113),x=82,g=2)-rarch(14.5,z+1,z-20,x=82),-17,-15.9)+box(64,100,-17.4,-13,max(z-13.2,111.5),max(z-11.5,113)) for z in(ZT,ZT-DZ,ZT-2*DZ)])
for x in(55,109):
    for y in(-16,24): s,_=turret(5.,200,220,0,corbel=5,c=(9,9)); tw+=s.translate([x,y,0])
tw+=box(82-13,82+13,24,24+7,FL,150)*0 if 0 else M()
# ---- stair viaduct: colonnade in front of the camshaft, great arches below
TN,CO=np.tan(INC),np.cos(INC); LX=lambda x,h:11.2+(x+78)*TN+h/CO; CY=-57; PX=9*CO/2
def strip(x0,x1,h0,h1): return CS([[(x0,LX(x0,h0)),(x1,LX(x1,h0)),(x1,LX(x1,h1)),(x0,LX(x0,h1))]])
both=lambda cs,a,b:xz(cs,CY-b,CY-a)+xz(cs,CY+a,CY+b)
xs=np.arange(-95.5,96,PX); f=[]
inner=both(strip(-97,97,15,29.4),4.6,6.7)-both(CS.batch_boolean([rarch(1.35,LX(x,25.9),LX(x,22.4),x=x,n=8) for x in xs],OpType.Add),4,8)+both(strip(-97,97,28.7,30.2),4.6,7.2)       # arched rail, right against the pistons: it guides them and the balls
slab=both(strip(-92,108,14.7,17),4.6,17.2)
steps=both(CS.batch_boolean([CS([[(x,LX(x,16)),(x+PX+.02,LX(x+PX,16)),(x+PX+.02,LX(x+PX,17.2)),(x,LX(x+PX,17.2))]]) for x in np.arange(-91,103,PX)],OpType.Add),6.6,15.2)
par=both(strip(-92,103,16.8,23),15.2,16.9)-both(CS.batch_boolean([rarch(1.55,LX(x,20.3),LX(x,18.1),x=x,n=8) for x in np.arange(-89,102,PX)],OpType.Add),14,18)+both(strip(-92,103,22.5,24),14.7,17.4)
arcade=both(strip(-90,110,-17,17),14.7,17.2)-both(CS.batch_boolean([rarch(3.1,LX(x-3.1,12.6)-3.1,LX(x+3.1,-15.2),x=x) for x in np.arange(-86,105,2*PX)],OpType.Add),14,18)
f=inner+slab+steps+par+arcade; line=lambda x:LX(x,-15.6); Y0w,Y1w=-75,-39; wall=xz(CS([[(-60,FL),(118,FL),(118,line(118)),(-60,line(-60))]]),Y0w,Y1w)
AR=[(-14,9,4),(17,12,12),(54,17,19),(90.5,12.5,36)]; holes=add([xz(rarch(a,z,FL-1,x=x),-90,-20) for x,a,z in AR]); wall-=holes
wall+=add([xz(rarch(a,z,FL,x=x,g=2.3),Y0w-1.5,Y0w+.1) for x,a,z in AR]+[box(x+q*(a+1.15)-1.75,x+q*(a+1.15)+1.75,Y0w-2.,Y0w+.1,FL,3) for x,a,z in AR for q in(-1,1)]+[box(x+q*(a+1.15)-1.6,x+q*(a+1.15)+1.6,Y0w-1.9,Y0w+.1,z-1.2,z+.4) for x,a,z in AR for q in(-1,1)])-holes
et=lambda m:winface(winface(m,126,1,8,82,62,-57.5,2.6,.9),126,1,8,32,12,-57.5,2.6,.9)
ends_=box(-90,-80,-76,-70,FL,13)+box(-91.2,-78.8,-77,-69.4,11,13.6)+(box(104.5,126,-76,-39,FL,103.4))+box(103.6,127,-77,-38,101.6,103.4)+box(109,126,-77,-39,52,54)
ends_=et(ends_); fr=lambda zs,zb:bifora(6.2,zs,zb,117.)
for zs,zb in((84,62),(32,12)): b,l,r=fr(zs,zb); ends_=ends_-xz(b,-80,-75.1)-xz(l,-80,-73.4)+xz(r,-77.,-75.5)+box(108.4,125.6,-77,-75.5,zb-1.8,zb)
stair=clear('stair viaduct',((f+wall+ends_)-add([sweep(c,4.35) for c in T_.values()])).trim_by_plane([0,0,1],FL),skip=('pistons','blue balls')); tw=clear('tipping tower',tw-keepout)
def bx(i): o=FULL['S'][i]; c,z=np.array(o['c']),np.array(o['s'])/2; return box(c[0]-z[0],c[0]+z[0],c[1]-z[1],c[1]+z[1],c[2]-z[2],c[2]+z[2])
ycyl=lambda x,z,r,y0,y1,n=48:M.cylinder(y1-y0,r,r,n).rotate([-90,0,0]).translate([x,y0,z])
xcyl=lambda y,z,r,x0,x1,n=48:M.cylinder(x1-x0,r,r,n).rotate([0,90,0]).translate([x0,y,z])
al4=add([sweep(c,4.3) for c in T_.values()])
# keep: jamb fins guide the balls up the screw, a stone bush holds the screw's top, cheeks steer the exit
fin=[]
ZF,ZE=32.,152.
for sg in(-1,1):
    q=np.array([[sg*4,-18,ZF+4.5],[sg*4,-16,ZF+16],[sg*4,-16,ZE-6]]+[[sg*4,-16-3*(1-np.cos(w)),ZE-6+3*np.sin(w)] for w in np.linspace(0,np.pi/2,7)[1:]]); jam=lambda z:box(min(sg*5.7,sg*7.6),max(sg*5.7,sg*7.6),-19.6,-18.,z-.5,z+.5)
    fin+=[M.batch_hull([M.sphere(1,12).translate(u.tolist()),M.sphere(1,12).translate(v.tolist()),jam(u[2]),jam(v[2])]) for u,v in zip(q,q[1:])]
fin=add(fin)-al4; cheek=add([box(min(q*4.4,q*5.9),max(q*4.4,q*5.9),-22.4,-14.4,146,156.4) for q in(-1,1)])
bush=cyl(23.2,166,172,n=64)-cyl(3.2,160,180)-add([xz(rarch(0.01,0,0),0,1)]) if 0 else cyl(23.2,166,172,n=64)-cyl(3.2,160,180)
keep=keep+fin+cheek+bush
# wheel tower: pierced stone pier with a round boss per wheel; stone arms carry the curved guides
pier=box(-79,-65,16.2,20.8,-3,192)-add([xz(rarch(4,z+8,z-8),10,30).translate([UX,0,0]) for z in(20,74,134)])+add([ycyl(UX,z,9.5,15.6,21.4) for z in UC])+box(-81,-63,15.4,21.6,0,6)+box(-80.4,-63.6,15.4,21.6,186,189)+add([box(x-1.6,x+1.6,16.2,20.8,189,194) for x in(-77.4,-72,-66.6)])
pier=pier-add([ycyl(UX,z,2.7,-20,30) for z in UC])-ycyl(UX,-3,2.2,0,30)
gd=[bx(i) for i in(38,39,40,41,43,44,45,46,48,49,50,51)]
for r,cz in zip(FULL['R'][16:22:2],UC):
    q=np.array(r['p'])[:,[0,2]]; nn=q-[UX,cz]; nn/=np.linalg.norm(nn,axis=1)[:,None]
    for a in range(len(q)-1):
        P2=lambda lo,hi:CS([[tuple(q[a]+nn[a]*lo),tuple(q[a+1]+nn[a+1]*lo),tuple(q[a+1]+nn[a+1]*hi),tuple(q[a]+nn[a]*hi)][::-1]]) 
        fx=lambda cs:cs if cs.area()>0 else CS([[tuple(v) for v in (q[a]+nn[a]*0,)]])
        for y0,y1,lo,hi in((3.4,5.6,-.7,4.2),(-5.6,-3.4,-.7,4.2),(-5.6,5.6,2.4,4.2)):
            pg=[q[a]+nn[a]*lo,q[a+1]+nn[a+1]*lo,q[a+1]+nn[a+1]*hi,q[a]+nn[a]*hi]; ar_=sum(pg[k][0]*pg[(k+1)%4][1]-pg[(k+1)%4][0]*pg[k][1] for k in range(4)); pg=pg if ar_>0 else pg[::-1]; gd.append(xz(CS([[tuple(map(float,v)) for v in pg]]),y0,y1))
gd=add(gd)-al4-EV['lift wheels']-EV['lift gears']; gate=add([box(-45.6,-36.4,min(q*4.4,q*5.9),max(q*4.4,q*5.9),39,60) for q in(-1,1)])-add([xz(rarch(1.6,54,46,x=x),-9,9) for x in(-43.3,-38.7)])
# wheel house: stone wrapped round each C guide, so half of every wheel is open and half sits behind windows
disc=lambda z,r,y0,y1:ycyl(UX,z,r,y0,y1,128)
def win(z,ang,y0,y1,r0=12.5,r1=25.,h=10.):
    w=np.tan(np.radians(h)); a=r1*w; pts=[(r0,-r0*w)]+[(r1+a*np.sin(t),-a*np.cos(t)) for t in np.linspace(0,np.pi,14)]+[(r0,r0*w)]; c,q=np.cos(np.radians(ang)),np.sin(np.radians(ang)); return xz(CS([[(UX+u*c-v*q,z+u*q+v*c) for u,v in pts]]),y0,y1)
YF,YB=(-9.4,-7.2),(16.2,20.8); RO=39.4; hs=[]
for i_,z in enumerate(UC):
    side=-1 if i_==1 else 1; x0_,x1_=sorted((UX,UX+side*60)); half=box(x0_,x1_,-30,40,-5,260); body=[]
    for y0_,y1_ in(YF,YB):
        f_=disc(z,RO,y0_,y1_)
        if i_==0: f_+=box(UX,UX+RO,y0_,y1_,0,z)
        f_=f_^half; f_-=add([win(z,(0 if side>0 else 180)+q,y0_-1,y1_+1) for q in(-54,-27,0,27,54)])
        if i_==0: f_-=xz(rarch(3.,8,-1,x=UX+31.5),y0_-1,y1_+1)+xz(rarch(3.,5,-1,x=UX+21),y0_-1,y1_+1)
        oy=(y0_-.7,y0_+.1) if y0_<0 else(y1_-.1,y1_+.7)
        f_+=((disc(z,RO+.5,*oy)-disc(z,RO-2,oy[0]-1,oy[1]+1))^half)+((disc(z,12.4,*oy)-disc(z,10.6,oy[0]-1,oy[1]+1))^half); body.append(f_)
    sh=(disc(z,RO,YF[0],YB[1])-disc(z,37.2,-30,40))^half
    if i_==0: sh=(sh^box(-200,200,-50,50,z,300))+box(UX+37.2,UX+RO,YF[0],YB[1],0,z)
    for q in range(-60,61,20):
        if i_==0 and q<0: continue
        w_=M.extrude(rarch(2.2,1.6,-3.),60).rotate([90,0,90]).translate([0,11,0]); sh-=w_.rotate([0,float(-q if side>0 else 180+q),0]).translate([UX,0,float(z)])
    if i_==0: sh-=add([M.extrude(rarch(2.4,b+9,b),60).rotate([90,0,90]).translate([UX,y,0]) for b in(4,24) for y in(-1,10)])
    h_=add(body+[sh])
    for zz in UC:
        if zz!=z: h_-=disc(zz,34.6,-30,40)
    hs.append(h_)
house=add(hs)-add([sweep(T_[k]+[0,0,dz],5.3) for k in T_ for dz in(0,3.5)])-add([EV[k] for k in('lift wheels','lift gears','arms','balls','red balls','blue balls','base gears')])
fp=box(-75,-69,YF[0]-.4,YF[1],0,186)-add([xz(rarch(1.5,z+3,z-8),-20,0).translate([UX,0,0]) for z in(22,74,134)])+add([ycyl(UX,z,8.,-10.6,-6.2) for z in UC])+box(-77,-67,-10.6,-6.8,1.5,5)+box(-76.5,-67.5,-10.6,-6.8,183,186)
fp=fp-add([ycyl(UX,z,2.7,-30,30) for z in UC])-add([sweep(T_[k],5.) for k in T_])
house=add([q for q in (house+fp+pier).decompose() if q.volume()>60])-add([ycyl(UX,z,2.7,-30,30) for z in UC])-ycyl(UX,-3,2.2,-30,30)
wheel=house+gd+gate
# tipping tower: forks for the dowels, zigzag castle stair up the back wall, balconies that turn each ball
tf=[bx(i) for i in(88,89,90,91,93,94,95,97,98,99,101,102,103)]; pins=add([ycyl(XL if i%2==0 else XR,ZT-i*DZ,1.03,5,22,24) for i in range(4)])
for i in range(5):
    x0,x1=(XL,XR) if i%2==0 else(XR,XL); z0,z1=ZT-i*DZ-4,ZT-(i+1)*DZ-4; ns=9; dx,dz=(x1-x0)/ns,(z1-z0)/ns
    for k_ in range(ns): xa,xb=sorted((x0+k_*dx,x0+(k_+1)*dx)); zt=z0+k_*dz; tf.append(box(xa-.01,xb+.01,17,23,max(zt-9,0),zt) if zt>1 else M())
for i in range(1,5):
    s_=1 if i%2 else -1; xb=(XR if s_>0 else XL)+s_*12.17; z=ZT-i*DZ; lo,hi=sorted((xb,xb+s_*1.8)); a,b=sorted((xb-s_*17,xb+s_*1.8))
    ck=add([box(a,b,min(q*4.8,q*6.1),max(q*4.8,q*6.1),z+10,z+19) for q in(-1,1)])-add([xz(rarch(1.7,z+14.5,z+11.5,x=x),-9,9) for x in np.linspace(a+3.2,b-3.6,3)])
    lb,hb=sorted((xb+s_*1.8,xb-s_*14)); tf+=[box(lo,hi,-6.1,6.1,z+3,z+27),box(lo-.4,hi+.4,-6.8,6.8,z+26.4,z+28),ck,box(lb,hb,6,18,z+13,z+19)]
tf=add(tf)-pins-add([M.extrude(rarch(1.25,ZT-i*DZ+22,ZT-i*DZ+14.5),6).rotate([90,0,90]).translate([(XR if i%2 else XL)+(1 if i%2 else -1)*13.07-3,y_,0]) for i in range(1,5) for y_ in(-3.3,0,3.3)])
cat_=run(np.c_[np.linspace(108.5,52,60),np.zeros(60),np.linspace(62.06,55.12,60)]); 
tf-=add([sweep(T_[k],5.) for k in('p1','p2')]); from stairarm import arm as _arm
sw=[]
for i in range(4):
    A_=_arm(i>0,6.5); g_=[(0,0,0)]+[(x,y,z) for x in(-.7,.7) for y in(-.7,.7) for z in(-.7,.7)]
    for q in np.linspace(0,22,9):
        m_=A_.rotate([0,float(q),0]); m_=m_ if i%2==0 else m_.mirror((1,0,0)); sw+=[m_.translate([(XL if i%2==0 else XR)+d[0],d[1],ZT-i*DZ+d[2]]) for d in g_]
sw=add(sw); cat_=cat_-sw; tf-=sw; tw=(tw-sw)
for i in range(3): z_=ZT-DZ*i; tw=winface(tw,109 if i%2==0 else 55,1 if i%2==0 else -1,9.4 if i==0 else 7.4,z_+(8 if i==0 else 1.8),z_-(1 if i==0 else 5))
tw=tw-sw-keepout+tf+cat_+box(78,86,-5,16.4,45,53.5)
# escalator bearings: split blocks, upper half is a separate cap
e_=202.; blk=inc(box(196.6,207.4,-16.2,16.2,-17,15.5)); pk=inc(M.cylinder(7.3,12.08,12.08,64).rotate([0,90,0]).translate([e_-3.65,0,0])+M.cylinder(30,8,8,48).rotate([0,90,0]).translate([e_-15,0,0])); up=inc(box(150,260,-40,40,0,60)); dw=inc(box(-60,260,-40,40,-60,0))
lowb=inc(box(-11,-6.6,-15,15,-16,9)).trim_by_plane([0,0,1],FL); lp=inc(M.cylinder(40,3.7,3.7,48).rotate([0,90,0]).translate([-30,0,0])); upl=inc(box(-60,60,-40,40,0,60))
mid=inc(box(93.1,95.9,-15,15,-17,0))-inc(M.cylinder(20,3.7,3.7,48).rotate([0,90,0]).translate([85,0,0]))
bol=lambda x,y,z0,z1:inc(cyl(1.05,z0,z1,x=x,y=y,n=20)); bolt=add([bol(e_,y,-8,8) for y in(-14.1,14.1)]+[bol(-8.8,y,-6,6) for y in(-9,9)])
stair=(stair-blk-lowb)+(blk^dw)-pk+(box(103.5,116,-71,-43,0,70)-blk-pk-EV['camshaft'])+(lowb^inc(box(-60,60,-40,40,-60,0)))-lp+mid-bolt
caps=((blk^up)-pk)+((lowb^upl)-lp)-bolt; caps=caps-al4; stair=stair-caps
stair-=inc(box(196.3,207.7,-16.5,16.5,-.2,40))
C0=np.array([113.,-57.,0]); aop=[(180,5.5,1),(84,6.7,1),(134.5,3,0)]+[(235.3+49.5*i,4.2,0) for i in range(4)]
ro=cyl(15,103.4,105.2,n=96)+cyl(14.6,105,126,n=96)-cyl(12.4,103,130,n=96)-add([M.extrude(rarch(a,117,106.2 if not o else 100),30).rotate([90,0,90]).rotate([0,0,float(t)]) for t,a,o in aop])
ro+=add([(M.extrude(rarch(a,117,117,g=1.1)-rarch(a,117,116),15.1).rotate([90,0,90])-cyl(14,0,200)).rotate([0,0,float(t)]) for t,a,o in aop])
ro+=cyl(15.4,125,126.4,n=96)-cyl(12.4,120,130,n=96)+cyl(16,126.4,128,n=96)-cyl(12.4,120,130,n=96)+((M.sphere(14.2,96)-M.sphere(12.6,96)).trim_by_plane([0,0,1],0)).translate([0,0,128])
ro+=add([((M.cylinder(1.4,14.9,14.9,96).translate([0,0,-.7]).rotate([90,0,0])-M.sphere(13.6,64)).trim_by_plane([0,0,1],0)).rotate([0,0,float(a)]) for a in(0,45,90,135)]).translate([0,0,128])+cyl(3.,142,144,n=32)+cyl(1.6,143.5,146,n=24)+M.sphere(1.9,24).translate([0,0,147])
ro=clear('rotunda',ro.translate(C0.tolist())-add([sweep(T_[k],5.) for k in('p1','p2')]),skip=('blue balls','camshaft','bought parts'))-blk-caps-stair; put('rotunda','stone',ro)
put('bearing caps','cap',caps)
stair-=al4
ex=T_['p1'][:40]; exit_=add([M.batch_hull([M.sphere(4.05,32).translate(u.tolist()),M.sphere(4.05,32).translate(v.tolist())]) for u,v in zip(ex,ex[1:])])+(sweep(ex,4.7,24)^box(2.5,8,-26,-15,149.5,160))
big=[q for q in (add([keep,tw,stair,wheel,add(FORK)])-exit_).decompose() if q.volume()>20]; put('castle','stone',add(big)); [print('   piece %.0f mm3'%q.volume(),np.round(q.bounding_box(),0).tolist()) for q in sorted(big,key=lambda q:-q.volume())]
# ---- rock: one spire behind the keep, broken cliffs at the feet
def cliff(L): return add([rock(r,FL-2,z,sd,flare=fl,nt=64 if r>10 else 40,dz=1.8,waist=.05).translate([x,y,0]) for x,y,r,z,sd,fl in L])
spire=[(-3,58,10,268,201,.5),(6,55,9.5,246,231,.5),(-9,53,8.5,222,232,.5),(13,58,9,204,203,.4),(-17,58,9,186,202,.4),(3,47,6.5,150,233,.4),(20,52,7,150,234,.4),(-23,52,7,128,235,.4),(-29,59,8,104,204,.3),(29,59,8,84,205,.3),(-40,58,7,46,206,.3),(41,58,6,34,207,.3)]
feet=[(116,-38,12,26,211,.3),(122,-55,9,6,212,.3),(104,-34,8,2,213,.3),(121,-18,8,46,214,.3),(120,2,8,20,215,.3),(118,22,8,34,216,.3),(108,48,11,58,217,.3),(92,52,8,24,218,.3),(-117,-22,7,-6,222,.3),(-120,20,7,14,223,.3),(-112,48,11,72,224,.3),(-97,52,8,30,225,.3),(-122,36,6,32,226,.3),(-79,54,7,-2,227,.3),(-88,-58,9,-12,228,.3),(-30,-58,8,-24,229,.3),(35,-58,8,-16,230,.3),(100,-58,9,-8,231,.3),(66,48,7,4,232,.3),(-60,52,6,-14,233,.3)]
PR=[(u,v,rocktop(u,v)) for u,v,_ in CP if rocktop(u,v)>0]; print('pillars on rock',np.round(PR).tolist())
feet=[f for f in feet if all(np.hypot(f[0]-u,f[1]-v)>15 for u,v,_ in PR)]+[(u,v,13.5,z,240+i,.35) for i,(u,v,z) in enumerate(PR)]; nofix={(u,v) for u,v,_ in PR}
feet=[(x,y,r,z,*q) if (x,y) in nofix else (min(max(x,-125+1.3*r),127-1.3*r),min(max(y,-76+1.3*r),68-1.3*r),r,z,*q) for x,y,r,z,*q in feet if z>5]; rk=(cliff(spire+feet).trim_by_plane([0,0,1],FL)^box(*BX,FL,400))-add([sweep(c,8.4) for c in T_.values()]); rk=clear('rock',rk,200); rk=add([q for q in rk.decompose() if q.volume()>200]); put('rock','rock',rk,.25)
g=np.random.default_rng(5)
def pine(x,y,z,s): return cyl(.45,z-2,z+s*2.2,n=8,x=x,y=y)+add([M.batch_hull([cyl(s*q,z+s*k,z+s*k+.4,n=9,x=x+dx*s,y=y+dy*s),cyl(.3,z+s*k-.6*s*q,z+s*k,n=6,x=x+dx*s,y=y+dy*s),M.sphere(s*q*.45,8).translate([x+dx*s,y+dy*s,z+s*k+.5*s*q])]) for q,k,dx,dy in((1.,1.4,.35,0),(.8,2.0,-.35,.2),(.55,2.6,.1,-.1))])
put('trees','leaf',add([pine(x+g.uniform(-.5,.5)*r,y+g.uniform(-.6,.3)*r,z-.6,g.uniform(1.9,3.2)) for x,y,r,z,*_ in spire+feet for k_ in range(2) if z>-10 and not((x,y) in nofix and k_)]))
x0,x1,y0,y1=BX; ZL=-18.; SP=-9.
hol=add([box(-125,-66,-70.5,-46,-9,3),box(-118.9,-111.1,-48,-25,-9,3),box(-92,-52,-4.3,14.4,-9,3),box(59,67,-12,12,-9,3),cyl(10.4,-9,5)])
tray=box(*BX,BF-3,BF)+add([box(x,x+w,y,y+8,BF,SP) for x,w in((x0,8),(-45,8),(40,8),(x1-8,8)) for y in(y0,y1-8)])
lid=box(*BX,-3,0)-hol+(box(*BX,SP,-2.9)-box(x0+3,x1-3,y0+3,y1-3,-20,0))+add([box(x,x+8,y,y+8,SP,-2.9) for x in(x0,x1-8) for y in(y0,y1-8)])
tray,lid=clear('tray',tray,200),clear('lid',lid,200)
def seat(bl,bore,z):      # one block cut at the shaft line: lower half in the tray, upper half hanging from the lid
    global tray,lid
    a,b=bl; tray+=box(*a,*b,BF,z)-bore; lid+=box(*a,*b,z,-2.9)-bore
for x in(-107,-52,53): seat(((x-2.2,x+2.2),(-6,6)),xcyl(0,ZL,2.7,x-9,x+9),ZL)
for x in(-38,34): seat(((x-5.2,x+5.2),(-15,15)),xcyl(0,ZL,12.08,x-3.65,x+3.65,64)+xcyl(0,ZL,8,x-9,x+9),ZL)
for y,z in((-19.663,-14.345),(-36.626,-3.749)):
    for xa,xb in((-121.2,-118.8),(-111.2,-108.8)): seat(((xa,xb),(y-3.2,y+3.2)),xcyl(y,z,1.05,-121.05,-108.95,24),z)
for ya,yb in((-11.8,-8.2),(16.2,20.8)): tray+=box(-77,-67,ya,yb,BF,-3)-ycyl(UX,-3,2.2,-20,30)
lid-=ycyl(UX,-3,2.2,-11.8,-7.9)+ycyl(UX,-3,2.2,14,21.2); lid+=box(-77,-67,-11.8,-8.2,-.8,1.5)
lid+=cyl(14.5,-3,6,n=64)-cyl(12.08,-1,9,n=64)-cyl(10.4,-9,9,n=64)
tray+=bx(18)+bx(19); lid+=add([box(68,84,y-3,y+3,-6.8,-2.9) for y in(-14,26)])
tray+=inc(M()) + box(-123,-120,-62,-52,BF,-6.4-0.) - inc(M.cylinder(60,3.7,3.7,48).rotate([0,90,0]).translate([-60,0,0]))
dow=add([cyl(1.05,-15.2,-2.8,x=x,y=y,n=20) for x in(x0+4,x1-4) for y in(y0+4,y1-4)]); tray-=dow; lid-=dow
put('tray','base',tray); put('lid','lid',lid)
print('box pieces',[(round(q.volume()),np.round(q.bounding_box()).astype(int).tolist()) for m_ in(tray,lid,caps) for q in m_.decompose()]); print('tray/lid overlap %.2f'%(tray^lid).volume())
al_stone=add([cols,vault,add(big),rk,ro]+decks); fl=[q for q in (al_stone+box(*BX,-3,0.02)).decompose()]; print('stone bodies incl. deck',[(round(q.volume()),np.round(q.bounding_box()).astype(int).tolist()) for q in sorted(fl,key=lambda q:-q.volume())])
al_=add([sweep(c,4.05,skip=(2,3)) for c in T_.values()])
for n,q in(('columns',cols),('castle',add(big)),('rock',rk)): x=q^al_; print(n,'in ball paths %.1f mm3'%x.volume())
json.dump(dict(parts=P,balls=dict(A=dict(dur=D['A']['dur'],p=D['A']['p']),B=dict(dur=D['B']['dur'],p=D['B']['p'])),per=dict(A=D['per'],B=D['TB']),routes={k:np.round(c[::4],1).tolist() for k,c in T_.items()}),open('../style/castle.json','w')); print('MB',os.path.getsize('../style/castle.json')/1e6,'castle pieces',len(big),'%.0fs'%(time.time()-t0))
x=add(big)^al_; print('  where',[(round(q.volume(),1),np.round(q.bounding_box(),1).tolist()) for q in x.decompose() if q.volume()>.3][:8])
