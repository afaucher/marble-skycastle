"""Stone-viaduct style on the machine's real routes (reference picture style). mm."""
from style import *
import fast_simplification as fs, time
t0=time.time(); T_=dict(np.load('../out/tracks2.npz')); h=open('../pub/index.html').read(); D,_=json.JSONDecoder().raw_decode(h[h.index('{"holes"'):])
UX,UC=-72.,[44.,104.,164.]; INC=np.radians(22); XL,XR,ZT,DZ=64.,100.,181.,31.; FL=-38.; P=[]
def put(name,mat,m,tol=0):
    t=tm(m); V,F=t.vertices,t.faces
    if tol: V,F=fs.simplify(V.astype('f4'),F.astype('i4'),target_reduction=tol)
    P.append(dict(n=name,m=mat,v=base64.b64encode((np.asarray(V)*100).round().astype('<i2').tobytes()).decode(),f=base64.b64encode(np.asarray(F).astype('<u4').tobytes()).decode())); print(name,len(F),'%.0fs'%(time.time()-t0),flush=True)
def rarch(a,zs,zb,x=0,g=0.,n=20): t=np.linspace(0,np.pi,n); return CS([[(x+a+g,zb)]+[(x+(a+g)*np.cos(q),zs+(a+g)*np.sin(q)) for q in t]+[(x-a-g,zb)]])
def sweep(c,r,n=10,skip=(0,0)): p=c[skip[0]:len(c)-skip[1]]; return add([M.batch_hull([M.sphere(r,n).translate(list(map(float,q))) for q in(u,v)]) for u,v in zip(p[:-4:4],p[4::4])])
keepout=add([sweep(c,4.9) for c in T_.values()])
# ---- mechanisms
W=[]; Gs=[]
def toothed(R,w,N,d=2.,hub=5,sp=6,rim=5.): return cyl(R-d/2,-w/2,w/2,n=N*2)-(cyl(R-rim,-w,w,n=72) if R>14 else M())+add([M.batch_hull([box(R-d,R-d+.1,-np.pi*R/N*.5,np.pi*R/N*.5,-w/2,w/2),box(R+d*.35,R+d*.35+.1,-np.pi*R/N*.28,np.pi*R/N*.28,-w/2,w/2)]).rotate([0,0,360*i/N]) for i in range(N)])+cyl(hub,-w/2-1,w/2+1)+(add([M.batch_hull([box(2,2.1,-2.6,2.6,-w*.35,w*.35),box(R-rim+.5,R-rim+.6,-1.7,1.7,-w*.35,w*.35)]).rotate([0,0,360*i/sp+15]) for i in range(sp)]) if R>14 else M())
for i,z in enumerate(UC):
    W.append((toothed(30,5,60)).rotate([90,0,0]).translate([UX,10.5,z]))
    W.append((cyl(25,-2.2,2.2,n=72)-cyl(20.5,-9,9,n=72)+cyl(4,-3,12)+add([M.batch_hull([box(2,2.1,-2.4,2.4,-1.5,1.5),box(21,21.1,-1.6,1.6,-1.5,1.5)]).rotate([0,0,60*j+20*i]) for j in range(6)])+add([box(24,30.5,-1.2,1.2,-2.2,2.2).rotate([0,0,40*j+8+20*i]) for j in range(9)])).rotate([90,0,0]).translate([UX,0,z]))
put('wheels','iron',add(W)); put('screw','iron',screw(),.3)
ROT=dict(x=[0,90,0],y=[90,0,0],z=[0,0,0],c=[0,68,0])
for o in D['S']:
    if o['t']=='gear' and o['name'] not in('u1','u2','u3'): Gs.append(toothed(o['N']*o.get('m',1)/2,o['w'],o['N'],hub=min(4,o['N']*o.get('m',1)/2)).rotate(ROT[o['ax']]).translate(o['c']))
    if o['t']=='cyl' and o['role']=='power':
        a,b=np.array(o['a']),np.array(o['b']); d=b-a; L=np.linalg.norm(d); Gs.append(cyl(o['r'],0,L,n=20).rotate([0,float(np.degrees(np.arccos(d[2]/L))),float(np.degrees(np.arctan2(d[1],d[0])))]).translate(a.tolist()))
    if o['t']=='worm': Gs.append(cyl(o['r'],-o['L']/2,o['L']/2).rotate([0,90,0]).translate(o['c']))
gears=add(Gs); put('gears','iron',gears); put('motor','motor',box(67,85,-22,32.6,-29,-7))
inc=lambda m:m.rotate([0,-22,0]).translate([-78,-57,11.2]); pist=[]
for i in range(22):
    q=np.radians(75*i); pist.append(cyl(8.5,-3.2,3.2,n=32).translate([5*np.cos(q),5*np.sin(q),0]).rotate([0,90,0]).translate([i*9,0,0])); pist.append(box(i*9-3.7,i*9+3.7,-4.4,4.4,8+4*np.sin(q),22+5*np.sin(q)))
put('camshaft','iron',inc(add([p for k,p in enumerate(pist) if k%2==0])+cyl(3.5,-8,206,n=24).rotate([0,90,0]))); put('steps','wood',inc(add(pist[1::2])))
A_=[]
for i in range(4):
    z=ZT-DZ*i; L=i%2==0; x=XL if L else XR; sg=1 if L else -1; A_.append((box(-11,27,-6,6,-6,-4.6)+box(-11,27,-6,-5,-6,-1.5)+box(-11,27,5,6,-6,-1.5)+box(-16,-9,-5,5,-9,-2)+cyl(2.5,-8,8,n=24).rotate([90,0,0]).translate([0,0,-4])).transform([[sg,0,0,0],[0,1,0,0],[0,0,1,0]]).rotate([0,sg*5,0]).translate([x,0,z]))
put('arms','wood',add(A_))
mech=box(-108,-36,-6,15,8,202)+cyl(17.6,-12,162)+gears+add([box(46,120,-7,9,ZT-DZ*i-14,ZT-DZ*i+9) for i in range(4)])+box(60,104,-8,8,50,190)+inc(cyl(13.6,-9,208,n=32).rotate([0,90,0])+box(-9,208,-4.6,4.6,0,32))+box(66,86,-23,34,-30,-6)
# ---- decks with pierced balustrades
def run(k,trim=(0,0)):
    c=T_[k]; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c[:,:2],axis=0),axis=1))]; a,b=trim[0],s[-1]-trim[1]; f=-4.5; n=int((b-a)//3.7); p=(b-a)/n; e=p/2+.35; at=lambda q:np.array([np.interp(q,s,c[:,j]) for j in range(3)])
    m=box(-e,e,-T-.5,T+.5,f-1.1,f)+M.batch_hull([box(-e,e,-T,T,f-1.2,f-1.1),box(-e,e,-T+1.8,T-1.8,f-3.,f-2.9)])+add([box(-e,e,min(q*5.4,q*6.9),max(q*5.4,q*6.9),f-.1,f+4.9) for q in(-1,1)])-M.extrude(rarch(1.15,2.3,0,n=7),30).rotate([90,0,0]).translate([0,15,f+.9])+add([box(-e,e,min(q*5.25,q*7.2),max(q*5.25,q*7.2),f+4.8,f+5.6) for q in(-1,1)])
    out=[]
    for i in range(n):
        q=a+(i+.5)*p; u,v=at(q-p/2),at(q+p/2); d=v-u; h_=np.hypot(d[0],d[1]); cx,sx=d[0]/h_,d[1]/h_; o=at(q); out.append(m.transform([[cx,-sx,0,o[0]],[sx,cx,0,o[1]],[d[2]/h_,0,1,o[2]]]))
    return add(out)
decks=[run('p0',(14,0)),run('p1',(6,8)),run('p2',(4,6)),run('ret',(0,4))]
for n,k,d in zip(['high bridge','viaduct','spiral road','return bridge'],T_ if 0 else ['p0','p1','p2','ret'],decks):
    o=add([sweep(c,4.3) for kk,c in T_.items() if kk!=k]); x=d^o; print('   other balls hit this deck: %.1f mm3'%x.volume()); put(n,'stone',d-o if x.volume()>0 else d)
# ---- tall slim columns that stand beside the stacked decks and carry every level they pass
al=np.concatenate([np.c_[c,np.full(len(c),i)] for i,c in enumerate([T_[k] for k in('p0','p1','p2','ret')])]); pts=[]
for i,k in enumerate(('p0','p1','p2','ret')):
    c=T_[k]; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c,axis=0),axis=1))]; t=np.gradient(c[:,:2],axis=0); t/=np.linalg.norm(t,axis=1)[:,None]
    for q in np.arange(8,s[-1]-6,6): j=np.searchsorted(s,q); pts.append((*c[j],-t[j,1],t[j,0]))
pts=np.array(pts); cov=np.zeros(len(pts),bool); X0,X1,Y0,Y1=-128,130,-76,66; cand=[]; R2=T+2.4
own=lambda x,y:(np.hypot(x,y)<30) or (54<x<110 and -20<y<25) or (-88<x<120 and -78<y<-37)
for x,y,z,nx,ny in pts:
    for sd in(-1,1):
        u,v=x+sd*R2*nx,y+sd*R2*ny
        if not(X0+3<u<X1-3 and Y0+3<v<Y1-3) or own(u,v): continue
        d=np.hypot(al[:,0]-u,al[:,1]-v); top=z; 
        if (d[(al[:,2]<top+4)]<T+2.0).any(): continue
        near=np.where((np.hypot(pts[:,0]-u,pts[:,1]-v)<21)&(pts[:,2]<=top+1))[0]; cand.append((u,v,top,near,np.hypot(pts[near,0]-u,pts[near,1]-v)<R2+1.2))
colm=lambda u,v,top:add([box(u-1.9,u+1.9,v-1.9,v+1.9,FL,top-5.6),box(u-2.8,u+2.8,v-2.8,v+2.8,FL,FL+5),box(u-2.5,u+2.5,v-2.5,v+2.5,top-6.6,top-5.2)])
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
        e=M.extrude(CS([prof if CS([prof]).area()>0 else prof[::-1]]),2.6).translate([0,0,-1.3]).rotate([90,0,0]); br.append(e.rotate([0,0,float(np.degrees(np.arctan2(y-v,x-u)))]).translate([u,v,z-4.5]))
    cols.append((m+add(br))-keepout)
cols=add(cols)-mech; cols=add([q for q in cols.decompose() if q.volume()>25]); put('columns','stone',cols); 
r_=np.hypot(pts[:,0],pts[:,1])<32; t_=(np.abs(pts[:,0]-82)<34)&(np.abs(pts[:,1])<31); un=~cov&~r_; print('columns',len(CP),'| support points',len(cov),'column',cov.sum(),'keep',(~cov&r_).sum(),'neither',un.sum()); print('  neither at',sorted({tuple((p[:3]/20).round().astype(int)*20) for p in pts[un]}))
# ---- keep: open arcaded drum round the screw, carrying the high bridge
def drum(r0,r1,z0,z1,n,a,zs,zb,ph=0): return cyl(r1,z0,z1,n=96)-cyl(r0,z0-1,z1+1,n=96)-add([M.extrude(rarch(a,zs,zb),60).rotate([90,0,90]).rotate([0,0,360*(i+ph)/n]) for i in range(n)])
K=[drum(18.2,20.4,z0,z1,8,5.6,z1-9.5,z0+(2.4 if j else -9),.0) for j,(z0,z1) in enumerate([(FL,26),(26,66),(66,108),(108,160)])]+[cyl(21.6,z-1.4,z,n=96)-cyl(18.2,0,300,n=96) for z in(26,66,108)]
K+=[cyl(20.4,157,162.5,25.5,n=96)-cyl(18.2,0,300,n=96),drum(22.6,25.5,162,179,16,2.9,171,164.5),cyl(26.6,178,181.5,n=96)-cyl(12,0,300),cyl(25.5,160.5,163,n=96)-cyl(18.2,0,300,n=96)]
keep=add(K)-keepout-(gears+cyl(17.4,-12,163)); 
# ---- drawbridge tower: square shell, arms and ball drops visible through tall arches
def sq(x0,x1,y0,y1,z0,z1,w): return box(x0,x1,y0,y1,z0,z1)-box(x0+w,x1-w,y0+w,y1-w,z0-1,z1+1)
tw=sq(55,109,-16,24,112,212,3.2)-add([xz(rarch(15,z+13,z-10,x=82),-30,0) for z in(ZT,ZT-DZ,ZT-2*DZ)])-add([xz(rarch(3,z+3,z-8,x=x),20,30) for z in(134,165,196) for x in(66,82,98)])-add([xz(rarch(2.1,z+2,z-6,x=x),-30,0) for z in(140,171,201) for x in(61,103)])
tw-=add([M.extrude(rarch(8,ZT-DZ*i+2,ZT-DZ*i-13),80).rotate([90,0,90]).translate([20,0,0]) for i in range(3)])     # arms reach out through the sides
tw+=add([box(x-2.2,x+2.2,y-2.2,y+2.2,FL,113) for x in(62,102) for y in(-18,19.8)])+(box(55,109,-16,24,109,113)-box(60,104,-10,18,0,200))+(box(53.6,110.4,-17.4,25.4,206,209)-box(58,106,-13,21,0,300))+M.batch_hull([box(55,109,-16,24,202,202.1),box(53.6,110.4,-17.4,25.4,206,206.1)])-box(58,106,-13,21,190,300)
tw+=add([m for y in((-17.4,-15),(23,25.4)) for m in merlons(60,104,*y,212,4,3,4)]+[m.rotate([0,0,90]).translate([x,0,0]) for x in(56,110.4) for m in merlons(-10,18,0,2.4,212,4,3,4)])+(box(53.6,110.4,-17.4,25.4,208.9,212)-box(56,108,-15,23,0,300))
for x in(55,109):
    for y in(-16,24): s,_=turret(5.,200,220,0,corbel=5,c=(9,9)); tw+=s.translate([x,y,0])
tw+=box(82-13,82+13,24,24+7,FL,150)*0 if 0 else M()
# ---- stair viaduct: colonnade in front of the camshaft, great arches below
f=[]
Yc=(-17.2,-14.7)
def arcade(y0,y1): return box(-9,207,y0,y1,-15.5,15)-add([xz(rarch(3.3,9.6,-14.,x=i*9+4.5),y0-3,y1+3) for i in range(-1,23)])
f+=[arcade(*Yc),arcade(14.7,17.2),box(-9,207,-18,-5.2,14.4,16),box(-9,207,5.2,18,14.4,16),box(-9,207,-18.2,-14.2,-16.6,-14.2),box(-9,207,14.2,18.2,-16.6,-14.2)]
bal=box(-9,207,-17,-15.4,16,21.4)-add([M.extrude(rarch(1.25,2.9,0,n=8),9).rotate([90,0,0]).translate([x,-11,16.9]) for x in np.arange(-6.5,206,3.75)]); f+=[bal,bal.translate([0,32.4,0]),box(-9,207,-17.7,-14.8,21.2,22.3),box(-9,207,14.8,17.7,21.2,22.3)]+[box(x-1.7,x+1.7,-18.6,-14.6,-15,23.6) for x in np.arange(0,205,45)]
f=inc(add(f)); line=lambda x:11.2+(x+78)*np.tan(INC)-15.6/np.cos(INC); Y0w,Y1w=-75,-39; wall=xz(CS([[(-84,FL),(118,FL),(118,line(118)),(-84,line(-84))]]),Y0w,Y1w)
AR=[(-49,17.5,-21.5),(5,24,-5),(66,26.5,18.5)]; holes=add([xz(rarch(a,z,FL-1,x=x),-90,-20) for x,a,z in AR]); wall-=holes; wall+=add([xz(rarch(a,z,z,x=x,g=3.4)-rarch(a,z,z-1,x=x),Y0w-1.6,Y0w+.1) for x,a,z in AR]+[box(x+q*(a+2.4)-2.6,x+q*(a+2.4)+2.6,Y0w-1.8,Y1w+1,z-2.4,z) for x,a,z in AR for q in(-1,1)])-holes
wall+=add([box(x-w,x+w,Y0w-2,Y1w+1,FL,z) for x,w,z in((-25.2,4.4,-24),(34.7,4.0,-12),(98,5,-8))])
ends_=box(-90,-80,-76,-60,FL,13)+box(-91.2,-78.8,-77,-59,11,13.6)+(box(110,125,-76,-40,FL,97)-xz(rarch(4.4,84,62,x=117.5),-80,-30)-M.extrude(rarch(8,80,62),60).rotate([90,0,90]).translate([90,-57.5,0]))+box(108.8,126.2,-77,-39,95,98)+box(109,126,-77,-39,52,54)
stair=(f+wall+ends_)-keepout-inc(cyl(14,-12,208,n=48).rotate([0,90,0])+box(-9,208,-5,5,0,40))
S=add([keep,tw-mech*0 if 0 else tw,stair]); S=(S-keepout-gears-box(66.5,85.5,-22.5,33,-29.5,-6.5)); big=[q for q in S.decompose() if q.volume()>20]; put('castle','stone',add(big))
# ---- rock: one spire behind the keep, broken cliffs at the feet
def cliff(L): return add([rock(r,FL-2,z,sd,flare=fl,nt=64 if r>10 else 40,dz=1.8,waist=.05).translate([x,y,0]) for x,y,r,z,sd,fl in L])
spire=[(-3,58,10,268,201,.5),(6,55,9.5,246,231,.5),(-9,53,8.5,222,232,.5),(13,58,9,204,203,.4),(-17,58,9,186,202,.4),(3,47,6.5,150,233,.4),(20,52,7,150,234,.4),(-23,52,7,128,235,.4),(-29,59,8,104,204,.3),(29,59,8,84,205,.3),(-40,58,7,46,206,.3),(41,58,6,34,207,.3)]
feet=[(116,-38,12,26,211,.3),(122,-55,9,6,212,.3),(104,-34,8,2,213,.3),(121,-18,8,46,214,.3),(120,2,8,20,215,.3),(118,22,8,34,216,.3),(108,48,11,58,217,.3),(92,52,8,24,218,.3),(-112,-40,10,12,221,.3),(-117,-22,7,-6,222,.3),(-120,20,7,14,223,.3),(-112,48,11,72,224,.3),(-97,52,8,30,225,.3),(-122,36,6,32,226,.3),(-79,54,7,-2,227,.3),(-88,-58,9,-12,228,.3),(-30,-58,8,-24,229,.3),(35,-58,8,-16,230,.3),(100,-58,9,-8,231,.3),(66,48,7,4,232,.3),(-60,52,6,-14,233,.3)]
rk=cliff(spire+feet)-add([sweep(c,8.4) for c in T_.values()])-mech; rk=add([q for q in rk.decompose() if q.volume()>200]); put('rock','rock',rk,.25)
g=np.random.default_rng(5)
def pine(x,y,z,s): return cyl(.45,z-2,z+s*2.2,n=8,x=x,y=y)+add([M.batch_hull([cyl(s*q,z+s*k,z+s*k+.4,n=9,x=x+dx*s,y=y+dy*s),cyl(.3,z+s*k-.6*s*q,z+s*k,n=6,x=x+dx*s,y=y+dy*s),M.sphere(s*q*.45,8).translate([x+dx*s,y+dy*s,z+s*k+.5*s*q])]) for q,k,dx,dy in((1.,1.4,.35,0),(.8,2.0,-.35,.2),(.55,2.6,.1,-.1))])
put('trees','leaf',add([pine(x+g.uniform(-.5,.5)*r,y+g.uniform(-.6,.3)*r,z-.6,g.uniform(1.9,3.2)) for x,y,r,z,*_ in spire+feet for _ in range(2) if z>-10]))
put('ground','ground',M.batch_hull([cyl(12,FL-5,FL,x=x,y=y,n=40) for x in(-120,122) for y in(-70,58)]))
al_=add([sweep(c,4.05,skip=(2,3)) for c in T_.values()])
for n,q in(('columns',cols),('castle',add(big)),('rock',rk)): x=q^al_; print(n,'in ball paths %.1f mm3'%x.volume())
json.dump(dict(parts=P,balls=dict(A=dict(dur=D['A']['dur'],p=D['A']['p']),B=dict(dur=D['B']['dur'],p=D['B']['p'])),per=dict(A=D['per'],B=D['TB']),routes={k:np.round(c[::4],1).tolist() for k,c in T_.items()}),open('../style/layout.json','w')); print('MB',os.path.getsize('../style/layout.json')/1e6,'castle pieces',len(big),'%.0fs'%(time.time()-t0))
