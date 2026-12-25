"""Castle massing on the machine's REAL routes and mechanisms. Rocks go only where the space is free."""
from style import *
import re, fast_simplification as fs
T_=dict(np.load('../out/tracks2.npz')); D=json.loads(re.search(r'(\{"holes".*?\})\s*;?\s*\n',open('../pub/index.html').read(),re.S).group(1)) if 0 else None
h=open('../pub/index.html').read(); i=h.index('{"holes"'); D,_=json.JSONDecoder().raw_decode(h[i:])
UX,UC,UR=-72.,[44.,104.,164.],30.; INC=np.radians(22); XL,XR,ZT,DZ=64.,100.,181.,31.
P=[]; RUN=[]
def put(name,col,m,grp,tol=0,**k):
    t=tm(m); V,F=t.vertices,t.faces
    if tol: V,F=fs.simplify(V.astype('f4'),F.astype('i4'),target_reduction=tol)
    P.append(dict(n=name,c=col,g=grp,v=base64.b64encode((np.asarray(V)*100).round().astype('<i2').tobytes()).decode(),f=base64.b64encode(np.asarray(F).astype('<u4').tobytes()).decode(),**k)); print(name,len(F),flush=True)
ST,RK,RF,GR,OR='#e2d8c4','#a88f78','#3f6675','#5f7d3a','#e8781e'
allp=np.concatenate([c[::3] for c in T_.values()])
stair=lambda x:11.2+(x+78)*np.tan(INC)+17.5                 # top of the diagonal lift at x
def free(x,y,r):                                              # tallest rock of radius r that fits at (x,y)
    z=999.; d=np.hypot(allp[:,0]-x,allp[:,1]-y); q=allp[d<r+8.6]
    if len(q): z=min(z,q[:,2].min()-8)
    hit=lambda x0,x1,y0,y1:x0-r<x<x1+r and y0-r<y<y1+r
    if hit(-107,-37,-9,23): z=min(z,6)                        # wheels
    if hit(-104,-40,-60,-9): z=min(z,24)                      # keep the wheels visible
    if np.hypot(x,y)<21+r: z=min(z,14)
    if hit(-13,13,-50,0): z=min(z,20)                         # keep the screw visible
    if hit(46,120,-13,20): z=min(z,40)
    if hit(50,114,-60,-13): z=min(z,34)
    if hit(-92,122,-68,-46): z=min(z,max(0,stair(x-r)-31))    # under the stair, clear of the pistons
    if y-r<-68: z=min(z,9 if x>-60 else 16)                   # camshaft stays visible
    return z
g=np.random.default_rng(12); C=[]; X0,X1,Y0,Y1=-126,128,-77,64   # base is 15 mm deeper at the back than today
def try_(x,y,r,want,k=.74):
    if not(X0+r*.75<x<X1-r*.75 and Y0+r*.75<y<Y1-r*.7): return
    if any(np.hypot(x-a,y-b)<(r+s)*k for a,b,s,_ in C): return
    z=min(free(x,y,r*1.12),want)
    if z>5: C.append((x,y,r,z))
back=[(-112,53,9,150),(-95,51,11,178),(-74,52,12,196),(-54,53,9,166),(-37,52,8,120),(-20,54,7,84),(-4,53,8,104),(13,54,7,72),(30,53,8,96),(47,52,9,138),(66,52,11,168),(86,52,12,190),(105,53,9,158),(119,54,7,112)]
for b in back: try_(*b,k=.6)
for _ in range(9000):
    r=g.uniform(4,9); x,y=g.uniform(X0,X1),g.uniform(Y0,Y1); try_(x,y,r,g.uniform(14,46) if y<38 else g.uniform(30,95))
print('rocks',len(C),'tallest',sorted([round(c[3]) for c in C])[-16:])
rk=[rock(r,-4,z,100+i,flare=.0 if r<9 else .1,nt=30 if r<9.5 else 44,dz=2.6,waist=.07) .translate([x,y,0]) for i,(x,y,r,z) in enumerate(C)]
put('rocks',RK,add(rk),'castle',.5)
tr=[bush(x+g.uniform(-r,r)*.4,y+g.uniform(-r,r)*.4,z,g.uniform(1.8,3),g) for x,y,r,z in C if g.random()<.42 and z<170]; put('trees',GR,add(tr),'castle',.3)
put('base','#b9a58f',M.batch_hull([cyl(10,-38,0,x=x,y=y,n=48) for x in(X0+8,X1-8) for y in(Y0+8,Y1-8)])-add([xz(lancet(11,-26,-36),-90,-70).translate([x,0,0]) for x in np.arange(-100,115,29)]),'castle')
# ---- bridges: a trough on arcades, warped onto the real routes
def grd(x,y): return max([z for a,b,r,z in C if np.hypot(a-x,b-y)<r*.85]+[0])
balls=add([M.batch_hull([M.sphere(4.9,12).translate(list(map(float,p))) for p in(u,v)]) for c in T_.values() for u,v in zip(c[8:-10:4],c[12:-6:4])])
def run(name,k,col,trim=(0,0)):
    c=T_[k]; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c[:,:2],axis=0),axis=1))]; L=s[-1]; t=np.gradient(c[:,:2],s,axis=0); t/=np.linalg.norm(t,axis=1)[:,None]
    at=lambda q:np.array([np.interp(q,s,c[:,j]) for j in range(3)])
    def warp(V):
        V=np.asarray(V); x,y,z=[np.interp(V[:,0],s,c[:,j]) for j in range(3)]; tx,ty=np.interp(V[:,0],s,t[:,0]),np.interp(V[:,0],s,t[:,1]); n=np.hypot(tx,ty); return np.c_[x-ty/n*V[:,1],y+tx/n*V[:,1],z+V[:,2]]
    a,b=trim[0],L-trim[1]; f=-4.5; parts=[box(a,b,-T,T,f-1.6,f)]+[box(a,b,min(q*IN,q*T),max(q*IN,q*T),f-.1,f+3.6) for q in(-1,1)]
    nb=max(1,round((b-a)/25)); w=(b-a)/nb; legs=0; cut=0
    for i in range(nb+1):
        q=a+i*w; x,y,z=at(min(max(q,a+2),b-2)); low=z+f
        others=np.concatenate([v if kk!=k else v[np.abs(s-q)>30] for kk,v in T_.items()]); d=np.hypot(others[:,0]-x,others[:,1]-y); under=others[(d<16)&(others[:,2]<z-9)]
        to=grd(x,y)-1.5; same=False
        if len(under): 
            top=under[under[:,2].argmax()]; near=np.hypot(top[0]-x,top[1]-y); hi=under[:,2].max(); j=under[np.hypot(under[:,0]-x,under[:,1]-y).argmin()]
            if np.hypot(j[0]-x,j[1]-y)<3.5: to=j[2]-1.5; same=True            # stands on the parapets of the deck below: the ball rolls through
            else: to=None
        for u in ((-107,-37,-9,23,205),(46,120,-13,20,195)): 
            if u[0]-3<x<u[1]+3 and u[2]-3<y<u[3]+3: to=None
        if np.hypot(x,y)<23: to=None
        if y<-44 and -92<x<122: to=None
        if y<-9 and abs(x)<11: to=None
        W=3.2
        for sd in(-1,1):
            y0,y1=sorted((sd*IN,sd*T))
            if to is None: parts.append(M.batch_hull([box(max(a,q-W),min(b,q+W),y0,y1,f-1.6,f-1.5),box(max(a,q-.4),min(b,q+.4),y0,y1,f-9,f-8.9)])); cut+=1
            else: parts.append(box(max(a,q-W/1.3),min(b,q+W/1.3),y0,y1,to-z,f-1)); legs+=1
        if i<nb:                                                        # pointed arch curtain on both sides
            h=min(rise((w-4.4)/2),16); aa=(w-4.4)/2; cr=xz(CS([[(q,f-1),(q+w,f-1),(q+w,f-3-h),(q,f-3-h)][::-1]])-lancet(aa,f-3-rise(aa),f-60,x=q+w/2),-T,T)
            cr-=box(q-1,q+w+1,-IN,IN,-99,f-1.5); parts.append(cr)
    m=add(parts).refine_to_length(6.).warp_batch(warp)-balls; m=add([q for q in m.decompose() if q.volume()>60]); put(name,col,m,'castle',.3); RUN.append(m); print('   piers',legs//2,'brackets',cut//2)
run('high bridge','p0',ST,(14,0)); run('viaduct','p1','#dccfb6',(6,8)); run('spiral road','p2',ST,(4,6)); run('return run','ret','#dccfb6',(0,4))
# ---- mechanisms (orange), simplified
W=[]
for i,z in enumerate(UC):
    q=cyl(24,-2.4,2.4,n=72)-cyl(19,-9,9,n=72)+cyl(4,-3,3)+add([box(0,22,-1.2,1.2,-1.6,1.6).rotate([0,0,60*j+20*i]) for j in range(6)])+add([box(23,31,-1.2,1.2,-2.4,2.4).rotate([0,0,40*j+8+20*i]) for j in range(9)]); W.append(q.rotate([90,0,0]).translate([UX,0,z]))
put('wheels',OR,add(W),'mech'); put('screw',OR,screw(),'mech',.3)
b=[];
for i in range(22):
    x=-78+i*9*np.cos(INC); z=11.2+i*9*np.sin(INC); top=z+17+4*np.sin(np.radians(75*i)); b.append(box(x-3.7,x+3.7,-62,-52,z+4,top))
sh=cyl(6,-6,205,n=24).rotate([0,90,0]).rotate([0,-22,0]).translate([-78,-57,11.2]); put('stair',OR,add(b)+sh,'mech')
A_=[]
for i in range(4):
    z=ZT-DZ*i; L=i%2==0; x=XL if L else XR; sg=1 if L else -1; A_.append((box(-11,27,-6,6,-6,-4)+box(-16,-9,-5,5,-9,-2)+cyl(2.5,-8,8,n=24).rotate([90,0,0]).translate([0,0,-4])).transform([[sg,0,0,0],[0,1,0,0],[0,0,1,0]]).rotate([0,sg*5,0]).translate([x,0,z]))
put('arms',OR,add(A_),'mech')
# ---- buildings
S=[];R=[]
def tw(x,y,*a,**k): s,r=turret(*a,c=(4,4),**k); S.append(s.translate([x,y,0])); r is None or R.append(r.translate([x,y,0]))
keepout=add([M.batch_hull([M.sphere(8.4,10).translate(list(map(float,p))) for p in(u,v)]) for c in T_.values() for u,v in zip(c[:-6:6],c[6::6])])
# keep: slim columns round the screw, a crown where the high bridge passes through
col=add([cyl(1.5,14,166,n=16).translate([19,0,0]).rotate([0,0,a]) for a in(-38,0,38,90,142,180,218)]); S.append((col-keepout)+(cyl(21,13,17)-cyl(18.4,0,99))+(cyl(19.5,158,165,24)+cyl(24,165,206)-cyl(18,100,204)))
cr=S.pop(); S.append(cr-add([M.extrude(lancet(5,196-rise(5),170),40).rotate([90,0,90]).rotate([0,0,a]) for a in(-90,-50,-130,50,90,130)])-add([M.extrude(lancet(8.6,201-rise(8.6),176),40).rotate([90,0,90]).rotate([0,0,a]) for a in(-1,161+0)])-keepout)
S.append(cyl(24,203,206,26)+cyl(26,206,208)); R.append(cyl(24,208,250,.2,n=64)+cyl(.7,247,256,n=10))
for a,r,z,rf in((-48,4.5,216,18),(-132,4.5,212,18),(60,5.5,226,22),(120,4.5,218,18)): tw(24*np.cos(np.radians(a)),24*np.sin(np.radians(a)),r,176,z,rf,corbel=4)
for x,y,r,z in [c for c in C if c[1]>45 and c[3]>90]:       # one castle or watchtower on each tall back pillar
    big=z>150; q=r*.62; tw(x,y,q,z-3,z+(34 if big else 20)+g.uniform(-4,8),q*3.0)
    if big: tw(x-q-1.5,y-2,q*.5,z+10,z+30,q*1.9,corbel=q*.45); tw(x+q+1,y+1,q*.45,z+4,z+23,q*1.8,corbel=q*.4)
# bridges between the back castles
big=sorted([c for c in C if c[1]>45 and c[3]>125])
for p,q in zip(big[:-1],big[1:]):
    d=np.hypot(q[0]-p[0],q[1]-p[1]); z=min(p[3],q[3])+5
    if d<48: a=(d-p[2]-q[2]*.6)/2; a=max(a,4); w=xz(CS([[(0,z-14),(d,z-14),(d,z),(0,z)]])-lancet(a,z-3-rise(a),z-60,x=d/2),-3,3); S.append(w.rotate([0,0,np.degrees(np.arctan2(q[1]-p[1],q[0]-p[0]))]).translate([p[0],p[1],0]))
put('castles',ST,add(S)-keepout,'castle',.35); put('roofs',RF,add(R)-keepout,'castle',.45)
# ---- checks: does any stone block a ball?
balls=add([M.batch_hull([M.sphere(4.05,12).translate(list(map(float,p))) for p in(u,v)]) for c in T_.values() for u,v in zip(c[8:-10:4],c[12:-6:4])])
for n_,q in zip(['rocks','high','viaduct','spiral','return'],[add(rk)]+RUN):
    x=q^balls; print(n_,'in ball paths %.1f mm3'%x.volume(),[np.round(c.bounding_box(),0).tolist() for c in sorted(x.decompose(),key=lambda c:-c.volume())[:4]])
B=dict(A=dict(dur=D['A']['dur'],p=D['A']['p']),B=dict(dur=D['B']['dur'],p=D['B']['p'])); print({k:(round(v['dur'],1),len(v['p'])) for k,v in B.items()},'per',D['per'],'TB',D['TB'])
RT={k:[np.round(c[::4],1).tolist()] for k,c in T_.items()}
json.dump(dict(parts=P,balls=B,per=dict(A=D['per'],B=D['TB']),routes={k:np.round(c[::4],1).tolist() for k,c in T_.items()}),open('../style/layout.json','w')); print('MB',os.path.getsize('../style/layout.json')/1e6)
