"""Stone-viaduct style on the machine's real routes (reference picture style). mm."""
from style import *
from stairarm import vee,yz
from arch import railsx
import fast_simplification as fs, time
t0=time.time(); T_=dict(np.load('../out/tracks2.npz')); c_=T_['p1']; q_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c_,axis=0),axis=1))]; c_[:,2]+=.55*np.clip((q_-q_[-1]+45)/45,0,1)**1.0; h=open('../pub/index.html').read(); D=json.load(open('../out/mach.json')); FULL=json.load(open('../out/mach_full.json'))
UX,UC=-72.,[44.,104.,164.]; INC=np.radians(22); XL,XR,ZT,DZ=64.,100.,181.,31.; FL=0.; BF=-38.; BX=(-126,128,-77,42); P=[]
def put(name,mat,m,tol=0):
    if mat=='stone': m=m-CHT
    t=tm(m); V,F=t.vertices,t.faces
    if tol: V,F=fs.simplify(V.astype('f4'),F.astype('i4'),target_reduction=tol)
    P.append(dict(n=name,m=mat,v=base64.b64encode((np.asarray(V)*100).round().astype('<i2').tobytes()).decode(),f=base64.b64encode(np.asarray(F).astype('<u4').tobytes()).decode())); print(name,len(F),'%.0fs'%(time.time()-t0),flush=True)
from masons import *
def sweep(c,r,n=10,skip=(0,0)): p=c[skip[0]:len(c)-skip[1]]; return add([M.batch_hull([M.sphere(r,n).translate(list(map(float,q))) for q in(u,v)]) for u,v in zip(p[:-4:4],p[4::4])])
q_=np.c_[np.linspace(102.4,51.,16),np.zeros(16),np.linspace(61.31,55.,16)]; CHT=add([M.batch_hull([M.sphere(4.05,24).translate(u.tolist()),M.sphere(4.05,24).translate(v.tolist())]) for u,v in zip(q_,q_[1:])])      # the ball's way down the chute under the arms
keepout=add([sweep(c,5.15) for c in T_.values()])
# ---- clearance envelopes of the real moving parts (envelope.py), plus pockets for bought parts
import pickle; EV=pickle.load(open('../out/env.pkl','rb')); ST_=[(a+np.array([0,-6. if a[0]<50 else -10.,0]),b+np.array([0,-6. if a[0]<50 else -10.,0])) if b[1]>40 and b[2]<0 else (a,b) for a,b in ((np.array(a,float),np.array(b,float)) for a,b in EV.pop('_static'))]; EV={k:M(Mesh(np.asarray(v,'f4'),np.asarray(f,'u4'))) for k,(v,f) in EV.items()}
print({k:v.status().name for k,v in EV.items()}); EV['bought parts']=add([box(a[0]-.3,b[0]+.3,a[1]-.3,b[1]+.3,a[2]-.3,b[2]+.3) for a,b in ST_ if min(b-a)>.5 and max(b-a)>27]); 
from envelope import load as mload_, group as mgrp_
PST=[]      # the steps' real sweep with .5 mm all round, for the road ends that must reach right up to them
for g_ in mload_():
    if g_['mov'] and mgrp_(g_['o'],g_['W0'])=='pistons':
        w_=np.unique((g_['v']@g_['R'][0].T+g_['t'][0]).round(3),axis=0); d_=(g_['t']-g_['t'][0]); d_=d_[[np.argmin(d_[:,2]),np.argmax(d_[:,2])]]
        PST.append(M.hull_points(np.concatenate([w_+d+np.array(o_)*.5 for d in d_ for o_ in((0,0,0),(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1))]).astype('f4')))
PST=add(PST); print('steps sweep',np.round(PST.bounding_box(),1).tolist())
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
    N=max(2,int((b-a)/2.4)); st=np.linspace(a,b,N+1); tg=np.gradient(c[:,:2],s,axis=0); nr=lambda q:(lambda t:np.array([-t[1],t[0],0])/np.hypot(*t))(np.array([np.interp(q,s,tg[:,j]) for j in(0,1)]))
    sec=[[(q*4.7,zb),(q*6,zb),(q*6,2.4),(q*4.7,2.4)] for q in(-1,1) for zb in((-4.6 if walls else -1.7),)]+[[(q*4.7,2.2),(q*6.4,2.2),(q*6.4,3.),(q*4.7,3.)] for q in(-1,1)]
    if not walls: sec+=[[(0,-5.95),(q*1.2,-5.95),(q*.55,-4.59),(0,-4.59)] for q in(-1,1)]+[[(q*.55,-4.59),(q*1.2,-5.95),(q*6,-2.2),(q*6,-1.475),(q*4.7,-1.475)] for q in(-1,1)]
    out=[]; fr_=[(at(q),nr(q)) for q in st]
    for (p0_,n0),(p1_,n1) in zip(fr_,fr_[1:]):
        for pl_ in sec: out.append(M.hull_points(np.array([p+m_*u+[0,0,v] for p,m_ in((p0_,n0),(p1_,n1)) for u,v in pl_])))
    cut=[]; qf=np.linspace(a,b,max(60,int((b-a)*4)))      # openings are spaced along each rail's own length, so a tight inside bend keeps its posts
    for sd in(-1,1):
        ln=np.array([at(q)+nr(q)*5.4*sd for q in qf]); l_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(ln[:,:2],axis=0),axis=1))]; k_=max(1,int(round(l_[-1]/3.75))); w_=min(1.15,l_[-1]/k_*.31); ar=M.extrude(rarch(w_,1.45-w_,-1.0,n=9),3.4).rotate([90,0,0]).translate([0,1.7,0])
        for q in np.interp((np.arange(k_)+.5)*l_[-1]/k_,l_,qf):
            m_=nr(q); o=at(q)+m_*5.4*sd; cut.append(ar.transform([[m_[1],m_[0],0,o[0]],[-m_[0],m_[1],0,o[1]],[0,0,1,o[2]]]))
    return add(out)-add(cut)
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
decks=[run('p0',(27,2.2))+run(ext(T_['p0'],5,0),(0,L_('p0')+5-33.4),1),run((lambda e_:np.r_[e_[:-1],[e_[-2]+[8.5,0,-.55]]])(ext(T_['p1'],0,8.5)),(6,0))+run('p1',(1.5,L_('p1')-6.6),1),run('p2',(-1.2,6)),run('ret',(0,12))]
for n,k,d in zip(['high bridge','viaduct','spiral road','return bridge'],T_ if 0 else ['p0','p1','p2','ret'],decks):
    o=add([sweep(c,5.1) for kk,c in T_.items() if kk!=k]); x=d^o; print('   other balls hit this deck: %.1f mm3'%x.volume()); c_=T_[k]; d-=add([M.batch_hull([M.sphere(4.05,20).translate(u.tolist()),M.sphere(4.05,20).translate(v.tolist())]) for u,v in zip(c_,c_[1:])]); d=clear(n,d-o if x.volume()>0 else d,skip=('red balls' if k in('p0','ret') else 'blue balls','arms' if k=='p0' else '','pistons'))-PST; put(n,'stone',d); print('   deck pieces',[(round(q.volume()),np.round(q.bounding_box()).astype(int).tolist()) for q in d.decompose()])
def rocktop(u,v):      # rock height under a pillar beside the spiral road, 0 = stands on the deck
    return 0      # no rock any more: every pier stands on the deck
    if not(u>70 and v>10 or u>105 and v>-30): return 0
    w=T_['p2']; w=w[np.hypot(w[:,0]-u,w[:,1]-v)<20]; return float(np.clip(w[:,2].min()-17,14,40)) if len(w) else 0
# ---- keep: open arcaded drum round the screw, carrying the high bridge
def drum(r0,r1,z0,z1,n,a,zs,zb,ph=0): return cyl(r1,z0,z1,n=96)-cyl(r0,z0-1,z1+1,n=96)-add([M.extrude(rarch(a,zs,zb),60).rotate([90,0,90]).rotate([0,0,360*(i+ph)/n]) for i in range(n)])
K=[drum(18.2,20.4,z0,z1,8,5.6,z1-9.5,z0+(2.4 if j else -1),.0) for j,(z0,z1) in enumerate([(FL,26),(26,66),(66,108),(108,160)])]+[cring(20.4,21.6,z-1.4,z)-cyl(18.2,0,300,n=96) for z in(26,66,108)]
K+=[cyl(20.4,157,162.5,25.5,n=96)-cyl(18.2,0,300,n=96),drum(22.9,25.5,162,179,10,5.9,167.4,163.6,.5),add([(M.extrude(rarch(5.9,167.4,167.4,g=1.1)-rarch(5.9,167.4,166),26.3).rotate([90,0,90])-cyl(25,100,300)).rotate([0,0,36.*i+18]) for i in range(10)]),cyl(26.6,179.1,181.5,n=96)-cyl(20,0,300),cyl(25.5,178,179.2,26.6,n=96)-cyl(20,0,300),cyl(25.5,162.4,163.6,n=96)-cyl(18.2,0,300,n=96)]
rot=lambda m,a:m.rotate([0,0,float(a)])
ar_=M.extrude(parch(2.25,177.2,176,n=12),40).rotate([90,0,90]); K+=[cyl(28.4,177.2,183,n=96)-cyl(23.6,170,185,n=96)-(add([rot(ar_,a+7.5) for a in np.arange(0,360,15)])-cyl(25.5,170,190,n=96))]      # battlements on a ring of corbels
K+=[rot(corbel(0,177.2,2.9,2,2.2,2.1).rotate([0,0,90]).translate([25.5,0,0])^cyl(28.4,170,190,n=96),a) for a in np.arange(0,360,15)]
K+=[rot(M.batch_hull([box(25.6,28.2,-2.4,2.4,182.8,187.2),box(25.6,27.,-2.4,2.4,187.2,188.3)]),a) for a in np.arange(7.5,360,15)]
K+=[mturret(3.4,180,196,4).translate([27*np.cos(np.radians(a)),27*np.sin(np.radians(a)),0]) for a in(45,135,225,315)]
K+=[rot(box(12.2,24,-.35,.35,181.3,181.9),a) for a in np.arange(0,360,30)]+[cyl(r_+.4,181.3,181.9,n=96)-cyl(r_-.4,181,182,n=96) for r_ in(13.5,18.5)]
crossing=add([sweep(T_['p0'],6.6)+sweep(T_['p0']+[0,0,6],6.6)]); keep=clear('keep',(add(K[:-0 or None])-crossing.trim_by_plane([0,0,1],181.2))-keepout)
# ---- drawbridge tower: square shell, arms and ball drops visible through tall arches
def sq(x0,x1,y0,y1,z0,z1,w): return box(x0,x1,y0,y1,z0,z1)-box(x0+w,x1-w,y0+w,y1-w,z0-1,z1+1)
def bifora(A,zs,zb,u=0,mu=.9):      # mu = half the middle post; thicker where a cut goes through it
    a=A/2-mu; big_=rarch(A,zs,zb,x=u); li=rarch(a,zs-1,zb,x=u-A/2)+rarch(a,zs-1,zb,x=u+A/2); t=np.linspace(0,2*np.pi,28)[:-1]; r=A*.23
    return big_,li+CS([[(u+r*np.cos(q),zs+A*.63+r*np.sin(q)) for q in t]]),rarch(A,zs,zb,x=u,g=1.5)-rarch(A,zs,zb-5,x=u)
def wface(m2,d0,d1,x,s): m=M.extrude(m2,d1-d0).rotate([90,0,90]).translate([d0,0,0]); return (m if s>0 else m.mirror((1,0,0))).translate([x,0,0])      # d = distance out of a wall face at x, facing s
def winface(m,x,s,A,zs,zb,u=0,deep=5.,recess=1.,mu=1.9): b,l,r=bifora(A,zs,zb,u,mu); return m-wface(b,-recess,3,x,s)-wface(l,-deep,3,x,s)+wface(r,-.5,1.1,x,s)+M.batch_hull([wface(CS([[(u-A-2.4,zb-q),(u+A+2.4,zb-q),(u+A+2.4,zb),(u-A-2.4,zb)]]),-.5,d,x,s) for q,d in((1.4,1.7),(2.8,.01))])
tw=sq(55,109,-16,24,112,212,3.2)-add([xz(rarch(14.5,z+1,max(z-11.5,113),x=82),-30,0) for z in(ZT,ZT-DZ,ZT-2*DZ)])-add([xz(rarch(3,z+3,z-8,x=x),20,30) for z in(134,165,193) for x in(66,82,98)])-add([xz(rarch(2.1,z+2,z-6,x=x),-30,0) for z in(140,171,197) for x in(61,103)])
tw-=add([M.extrude(rarch(10,ZT-DZ*i-1,ZT-DZ*i-19,up=.8),40).rotate([90,0,90]).translate([20 if i%2==0 else 90,0,0]) for i in range(3)])     # each beam's tail swings out through its own side
tw+=add([box(x-2.2,x+2.2,y-2.2,y+2.2,FL,113) for x,y in((57,-14.6),(104,-17.8),(104,19.8))])+box(77.5,86.5,15.5,24,107,113)+box(77.5,86.5,9.6,16.4,FL,113)+(box(55,109,-16,24,109,113)-M.batch_hull([box(58.4,105.6,-13.4,20.6,108.9,109),box(60,104,-10,18,113,113.1)]))
PT=2.4; bays=lambda L:np.linspace(-L/2+1.1,L/2-1.1,int(round(L/6))+1)      # battlements on a corbel table all round
tw+=add([ctable(bays(L),204.8,PT,210).rotate([0,0,r_]).translate([x,y,0]) for L,r_,x,y in((54,0,82,-16),(54,180,82,24),(40,-90,55,4),(40,90,109,4))])+box(55-PT,109+PT,-16-PT,24+PT,208.6,212)-box(58,106,-13,21,190,300)
def mer(w): return M.batch_hull([box(-w/2,w/2,0,2.4,211.9,214.8),box(-w/2,w/2,1.2,2.4,214.8,216.2)])      # merlon with a sloping cap, outer face y=0
tw+=add([mer(4).rotate([0,0,r_]).translate([x+(u if r_%180==0 else 0),y+(u if r_%180 else 0),0]) for L,r_,x,y in((44,0,82,-18.4),(44,180,82,26.4),(30,-90,52.6,4),(30,90,111.4,4)) for u in np.linspace(-L/2+2,L/2-2,int(L//7)+1)])
tw+=add([xz(rarch(14.5,z+1,max(z-11.5,113),x=82,g=2)-rarch(14.5,z+1,z-20,x=82),-17,-15.9)+sill(64,100,-16,1.5,max(z-13.,111.7),max(z-11.5,113))+add([sill(82+q*15.5-1.5,82+q*15.5+1.5,-16,1.3,spring(14.5,z+1)-1.6,spring(14.5,z+1)+.3) for q in(-1,1)]) for z in(ZT,ZT-DZ,ZT-2*DZ)])
for x in(55,109):
    for y in(-16,24): tw+=mturret(5.,200,220).translate([x,y,0])
tw+=box(82-13,82+13,24,24+7,FL,150)*0 if 0 else M()
# ---- stair viaduct: colonnade in front of the camshaft, great arches below
TN,CO=np.tan(INC),np.cos(INC); LX=lambda x,h:11.2+(x+78)*TN+h/CO; CY=-57; PX=9*CO/2
def strip(x0,x1,h0,h1): return CS([[(x0,LX(x0,h0)),(x1,LX(x1,h0)),(x1,LX(x1,h1)),(x0,LX(x0,h1))]])
both=lambda cs,a,b:xz(cs,CY-b,CY-a)+xz(cs,CY+a,CY+b)
xs=np.arange(-95.5,96,PX); f=[]
PG=[-78+9*CO*i for i in range(22)]      # foot of each step on the shaft line; every step slides square to the slope in its own pair of slots
inner=both(strip(-94,94,14.3,29.4),4.6,7.2)-both(CS.batch_boolean([rarch(1.35,LX(x,25.6),LX(x,22.2),x=x,n=10) for x in [p-24.8*np.sin(INC)+PX for p in PG]+[PG[0]-24.8*np.sin(INC)-PX]],OpType.Add),4,8)+both(strip(-94,94,28.7,30.2),4.6,7.5)
def taper(q,p,n,x_):      # a road's rail grows smoothly into the stair rail; p,n = road centre and sideways direction there
    if n[1]<0: n=-n
    f=lambda a,b:M.hull_points(np.array([p+n*v*q+[0,0,w] for v in a[:2] for w in a[2:]]+[[x_,CY+q*v,w] for v in b[:2] for w in b[2:]],float))
    return f((4.7,6,-1.7,2.4),(4.6,7.2,LX(x_,14.3),LX(x_,29.4)))+f((4.7,6.4,2.2,3.),(4.6,7.5,LX(x_,28.7),LX(x_,30.2)))
def stn(k,q): c=T_[k]; l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c[:,:2],axis=0),axis=1))]; j=np.searchsorted(l,q if q>=0 else l[-1]+q); j=min(max(j,1),len(c)-2); t=c[j+1,:2]-c[j-1,:2]; t/=np.hypot(*t); return c[j],np.array([-t[1],t[0],0.])
inner+=add([taper(q,*stn('p1',-1.),-93.8) for q in(-1,1)]+[taper(q,*stn('p2',6.),93.8) for q in(-1,1)])
slots=inc(add([box(9*i-1.45,9*i+1.45,min(q*4,q*6.15),max(q*4,q*6.15),12,60) for i in range(22) for q in(-1,1)]))
slab=both(strip(-92,108,14.7,17),4.6,17.2)+add([M.hull_points(np.array([(x_,CY+q*y_,LX(x_,h_)) for x_ in(-90,108) for y_,h_ in((5.,14.8),(14.8,14.8),(14.8,9.2))])) for q in(-1,1)])      # soffit rises towards the shaft, 55 degrees instead of 68

LZ=18.6; LXa,LXb=-109.,-99.2
land=(box(LXa,-90.6,-74.4,-39.6,FL,LZ-1.2)^box(LXa,LXb+9,-74.4,-39.6,FL,LZ-1.2))+(rband(LXa-.7,LXb+9,-75,-39,LZ-1.4,LZ,.6)^box(-200,LXb,-90,-20,0,99))
sr=(24.-LZ)/4
for k_ in range(4): land+=both(CS([[(-91-2.07*k_-2.07-.01,FL),(-90.8,FL),(-90.8,24-sr*(k_+1)),(-91-2.07*k_-2.07-.01,24-sr*(k_+1))]]) if 0 else CS([[(-91-2.07*(k_+1),FL),(-90.8,FL),(-90.8,24-sr*(k_+1)),(-91-2.07*(k_+1),24-sr*(k_+1))]]),6.6,17.4)
land-=M.extrude(rarch(13.2,1.9,-5),60).rotate([90,0,90]).translate([-130,CY,0])
land+=(M.extrude(rarch(13.2,1.9,FL,g=1.2)-rarch(13.2,1.9,-5),1.).rotate([90,0,90]).translate([LXa-.7,CY,0]))
def rl(P,h=4.2,k=5):      # balustrade along a line of floor points
    o=[]
    for a,b in zip(P,P[1:]):
        a,b=np.array(a,float),np.array(b,float); n_=max(1,int(round(np.hypot(*(b-a)[:2])/2.4)))
        for i in range(n_+1): p=a+(b-a)*i/n_; big_=i in(0,n_); r=.95 if big_ else .55; o.append(cyl(r,p[2]-.3,p[2]+(h+1.3 if big_ else h),n=14,x=p[0],y=p[1]))
        for r,h0,h1 in((.8,-.1,.6),(.85,h-.6,h+.4)): o.append(M.batch_hull([cyl(r,p[2]+h0,p[2]+h1,n=12,x=p[0],y=p[1]) for p in(a,b)]))
    return add(o)
for q in(-1,1): land+=rl([(-91.5,CY+q*16.2,24.),(LXb,CY+q*16.2,LZ),(LXa+.4,CY+q*16.8,LZ)])
land+=rl([(LXa+.4,CY-16.8,LZ),(LXa+.4,CY-6,LZ),(LXa+.4,CY+6,LZ),(LXa+.4,CY+16.8,LZ)])
land+=box(-100.6,-90.8,CY-7.2,CY+7.2,LZ-1,27.4)      # pier under the end of the road
land-=inc(box(-11.3,-6.3,-15.3,15.3,-17,9.3))
steps=both(CS.batch_boolean([CS([[(x,LX(x,16)),(x+PX+.02,LX(x+PX,16)),(x+PX+.02,LX(x+PX,17.2)),(x,LX(x+PX,17.2))]]) for x in np.arange(-91,103,PX)],OpType.Add),6.6,15.2)
par=both(strip(-92,103,16.8,23),15.2,16.9)-both(CS.batch_boolean([rarch(1.55,LX(x,20.3),LX(x,18.1),x=x,n=8) for x in np.arange(-89,102,PX)],OpType.Add),14,18)+both(strip(-92,103,22.5,24),14.7,17.4)
arcade=both(strip(-90,110,-17,17),14.7,17.2)-both(CS.batch_boolean([rarch(3.1,LX(x-3.1,12.6)-3.1,LX(x+3.1,-15.2),x=x) for x in np.arange(-86,105,2*PX)],OpType.Add),14,18)
f=inner+slab+steps+par+arcade+land; line=lambda x:LX(x,-15.6); Y0w,Y1w=-75,-39; wall=xz(CS([[(-60,FL),(118,FL),(118,line(118)),(-60,line(-60))]]),Y0w,Y1w)
AR=[(-14,9,4),(17,12,12),(54,17,19),(90.5,12.5,36)]; UPA=.5; zi_=lambda a,z:spring(a,z,UPA); holes=add([xz(rarch(a,z,FL-1,x=x,up=UPA),-90,-20) for x,a,z in AR]); wall-=holes
wall+=add([xz(rarch(a,z,FL,x=x,g=2.3,up=UPA),Y0w-1.5,Y0w+.1) for x,a,z in AR]+[sill(x+q*(a+1.15)-1.6,x+q*(a+1.15)+1.6,Y0w,1.9,zi_(a,z)-1.2,zi_(a,z)+.4) for x,a,z in AR for q in(-1,1) if zi_(a,z)>5]+[M.batch_hull([box(-60,118,Y0w-1.9,Y0w+.1,FL,3.4),box(-60,118,Y0w-.01,Y0w+.1,FL,7.)])])-holes      # sloping plinth along the foot
et=lambda m:winface(winface(m,126,1,8,82,62,-57,2.6,.9),126,1,8,32,12,-57,2.6,.9)
ends_=box(-90,-80,-76,-70,FL,13)+rband(-91.2,-78.8,-77,-69.4,11,13.6,1.)+(box(104.5,126,-76,-39,FL,103.4))+rband(103.5,127,-77,-38,101.6,103.4,1.)+sill(109,126,-76,1,52,54)
ends_=et(ends_); fr=lambda zs,zb:bifora(6.2,zs,zb,117.)
for zs,zb in((84,62),(32,12)): b,l,r=fr(zs,zb); ends_=ends_-xz(b,-80,-75.1)-xz(l,-80,-73.4)+xz(r,-77.,-75.5)+sill(108.4,125.6,-76,1,zb-1.6,zb)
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
for sg in(-1,1):      # side walls at the screw's mouth: they stop the turning screw dragging a waiting ball round sideways
    w_=lambda z0,z1,x0,x1,y0=-20.4,y1=-11.:box(min(sg*x0,sg*x1),max(sg*x0,sg*x1),y0,y1,z0,z1)
    fin+=[(w_(27.,46.,4.5,6.6)+M.batch_hull([w_(45.9,46,4.5,6.6),w_(50,50.1,5.4,6.6,-20.4,-17.)]))-cyl(13.9,0,200,n=96)]
fin=add(fin)-al4; cheek=add([box(min(q*4.4,q*5.9),max(q*4.4,q*5.9),-22.4,-14.4,146,156.4) for q in(-1,1)])
bush=cyl(23.2,166,172,n=64)-cyl(3.2,160,180)-add([xz(rarch(0.01,0,0),0,1)]) if 0 else cyl(23.2,166,172,n=64)-cyl(3.2,160,180)
T67=1/np.tan(np.radians(67)); rev=lambda p:M.revolve(CS([p]),96)
bush=rev([(3.2,160.2+T67*15),(18.2,157.9),(20.4,157.9),(20.4,163.6),(4.4,163.6+T67*16+.6),(4.4,171.4),(13.5,177.9),(23,171.4),(23.6,171.4),(23.6,181.5),(0,181.5),(0,173.7),(3.2,172.2)]); bush-=keepout; print('screw bearing',round(160.2+T67*15,1),'to 172.2')
keep=keep+fin+cheek+bush
# wheel tower: pierced stone pier with a round boss per wheel; stone arms carry the curved guides
pier=box(-79,-65,16.2,20.8,-3,192)-add([xz(rarch(4,z+8,z-b_),10,30).translate([UX,0,0]) for z,b_ in((20,8),(74,2.5),(134,2.5))])+add([ycyl(UX,z,9.5,15.6,21.4) for z in UC])+box(-81,-63,15.4,21.6,0,6)+rband(-80.4,-63.6,15.4,21.6,186,189,.8)+add([box(x-1.6,x+1.6,16.2,20.8,189,194) for x in(-77.4,-72,-66.6)])
pier=pier-add([ycyl(UX,z,2.7,-20,30) for z in UC])-ycyl(UX,-3,2.2,0,30)
gd=[]
for r,cz in zip(FULL['R'][16:22:2],UC):
    q=np.array(r['p'])[:,[0,2]]; nn=q-[UX,cz]; nn/=np.linalg.norm(nn,axis=1)[:,None]
    for a in range(len(q)-1):
        P2=lambda lo,hi:CS([[tuple(q[a]+nn[a]*lo),tuple(q[a+1]+nn[a+1]*lo),tuple(q[a+1]+nn[a+1]*hi),tuple(q[a]+nn[a]*hi)][::-1]]) 
        fx=lambda cs:cs if cs.area()>0 else CS([[tuple(v) for v in (q[a]+nn[a]*0,)]])
        for y0,y1,lo,hi in((3.4,5.6,-.7,4.2),(-5.6,-3.4,-.7,4.2),(-5.6,5.6,2.4,4.2)):
            pg=[q[a]+nn[a]*lo,q[a+1]+nn[a+1]*lo,q[a+1]+nn[a+1]*hi,q[a]+nn[a]*hi]; ar_=sum(pg[k][0]*pg[(k+1)%4][1]-pg[(k+1)%4][0]*pg[k][1] for k in range(4)); pg=pg if ar_>0 else pg[::-1]; gd.append(xz(CS([[tuple(map(float,v)) for v in pg]]),y0,y1))
gd=add(gd)-al4-EV['lift wheels']-EV['lift gears']; gate=add([box(-45.6,-36.4,min(q*4.4,q*5.9),max(q*4.4,q*5.9),39,60)+M.hull_points(np.array([(x,q*y,z) for y in(3.6,5.9) for x,z in((-34.2,33.2),(-46.4,38.8),(-46.4,39.6),(-34.2,39.6))],float))-EV['lift wheels']-EV['lift gears']-EV['red balls'] for q in(-1,1)])-add([xz(rarch(1.6,54,46,x=x),-9,9) for x in(-43.3,-38.7)])
# wheel house: stone wrapped round each C guide, so half of every wheel is open and half sits behind windows
disc=lambda z,r,y0,y1:ycyl(UX,z,r,y0,y1,128)
def tent(h,k=.45):      # trim an opening to a pointed head that carries itself: the peak goes where it keeps most of the opening
    p=np.vstack(h.to_polygons()); q=np.roll(p,-1,0); best=None
    for w in np.linspace(0,1,8)[:-1]:
        for x,z in p*(1-w)+q*w:
            g=h^CS([[(x-90,z-90*k),(x-90,z-200),(x+90,z-200),(x+90,z-90*k),(x,z)]])
            if best is None or g.area()>best.area()+1e-3: best=g
    return best
def win(z,ang,y0,y1,r0=12.5,r1=25.,h=10.):
    w=np.tan(np.radians(h)); a=r1*w; pts=[(r0,-r0*w)]+[(r1+a*np.sin(t),-a*np.cos(t)) for t in np.linspace(0,np.pi,14)]+[(r0,r0*w)]; c,q=np.cos(np.radians(ang)),np.sin(np.radians(ang)); return xz(tent(CS([[(UX+u*c-v*q,z+u*q+v*c) for u,v in pts]])),y0,y1)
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
        if i_<2 and q<0: continue
        w_=M.extrude(rarch(2.2,1.6,-3.),60).rotate([90,0,90]).translate([0,11,0]); sh-=(w_.rotate([0,float(-q),0]) if side>0 else w_.mirror((1,0,0)).rotate([0,float(q),0])).translate([UX,0,float(z)])
    if i_==0: sh-=add([M.extrude(rarch(2.4,b+9,b),60).rotate([90,0,90]).translate([UX,y,0]) for b in(4,24) for y in(-1,10)])
    h_=add(body+[sh])
    for zz in UC:
        if zz!=z: h_-=disc(zz,34.6,-30,40)
    hs.append(h_)
def gateway(c):      # clear way for a road through a wall: upright sides flush with its rails, pointed top at 45 degrees
    st=c[::3]; st=np.r_[st,c[-1:]] if len(c)%3!=1 else st; t=np.gradient(st[:,:2],axis=0); t/=np.linalg.norm(t,axis=1)[:,None]; n=np.c_[-t[:,1],t[:,0],np.zeros(len(t))]
    sc=[(u*q,v) for q in(-1,1) for u,v in((.6,-4.7),(4.75,-1.5),(4.75,6.5),(.01,11.2))]; pt=[np.array([p+m*u+[0,0,v] for u,v in sc]) for p,m in zip(st,n)]
    return add([M.hull_points(np.r_[a,b]) for a,b in zip(pt,pt[1:])])
# the middle drum's corners are rounded to follow the road that winds round it, so its wall rises straight off the road's rail
from shapely.geometry import Polygon as SP
from shapely.geometry.polygon import orient as ori_
lp1=T_['p1'][(T_['p1'][:,2]>66)&(T_['p1'][:,2]<100)&(T_['p1'][:,0]<UX+6)][::3]; print('loop round the middle drum',lp1[[0,len(lp1)//2,-1]].round().tolist())
def skirt(c,o):      # space over the road: upright by the drum's side (o = how much further in), then leaning out at 45 degrees
    t=np.gradient(c[:,:2],axis=0); t/=np.linalg.norm(t,axis=1)[:,None]; n=np.c_[-t[:,1],t[:,0],np.zeros(len(t))]; n*=np.sign(((np.array([UX,6.,0])-c)*n)[:,:2].sum(1))[:,None]
    sc=[(.6,-4.7),(4.75,-1.5),(4.75,7.),(-22,33.75),(-22,-4.7)] if not o else [(0,-7.),(4.75+o,-7.),(4.75+o,7.+.41*o),(-22,33.75+1.41*o),(-22,-7.)]
    pt=[np.array([p+m*u+[0,0,v] for u,v in sc]) for p,m in zip(c,n)]; return add([M.hull_points(np.r_[a,b]) for a,b in zip(pt,pt[1:])])
hd_=box(-140,UX,YF[0],YB[1],40,150); sk0=skirt(lp1,0); fill_=(disc(104,RO+.25,YF[0]-.7,YB[1]+.7)^box(-140,UX,-30,40,40,150)^skirt(lp1,2.3))-sk0; print('corner fill',round(fill_.volume()),'cut by gears',{k:round((fill_^EV[k]).volume(),1) for k in('lift wheels','lift gears','red balls')})
hs=[((h-sk0)+fill_) if i==1 else h for i,h in enumerate(hs)]
house=add(hs)-add([gateway(T_[k]) for k in('p1','p2','ret')])-add([sweep(T_[k]+[0,0,dz],5.3) for k in('p0','ret') for dz in(0,3.5)])-add([EV[k] for k in('lift wheels','lift gears','arms','balls','red balls','blue balls','base gears')])
fp=box(-75,-69,YF[0]-.4,YF[1],0,186)-add([xz(rarch(1.5,z+3,z-b_),-20,0).translate([UX,0,0]) for z,b_ in((22,8),(74,2.5),(134,2.5))])+add([ycyl(UX,z,8.,-10.6,-6.2) for z in UC])+box(-77,-67,-10.6,-6.8,1.5,5)+rband(-76.5,-67.5,-10.6,-6.4,183,186,.8)
fp=fp-add([ycyl(UX,z,2.7,-30,30) for z in UC])-add([sweep(T_[k],5.) for k in T_])
house=add([q for q in (house+fp+pier).decompose() if q.volume()>60])-add([ycyl(UX,z,2.7,-30,30) for z in UC])-ycyl(UX,-3,2.2,-30,30)
gd-=sk0; tie=add([((disc(z,37.6,-5.6,5.6)-disc(z,33.9,-9,9))^box(*sorted((UX,UX+(-1 if i==1 else 1)*60)),-30,40,-5,260)) for i,z in enumerate(UC)]+[((disc(z,37.6,-7.3,16.3)-disc(z,33.9,-30,40))^box(*sorted((UX,UX+(-1 if i==1 else 1)*(22 if i==0 else 17))),-30,40,z-40,z-20)) for i,z in enumerate(UC)])
# thin web behind the wheels that makes the wheel frame (split.py) one flat plate
wb_=lambda z,s_:((ycyl(UX,z,39.4,5.3,7.,128)-ycyl(UX,z,32.5,0,20,128))^box(*sorted((UX-s_*4,UX+s_*60)),-30,40,-5,260))
web=wb_(44,1)+wb_(104,-1)+wb_(164,1)+box(UX-17,UX+17,5.3,7.,66,82)+box(UX-17,UX+17,5.3,7.,126,142)
gd+=tie-al4-EV['lift wheels']-EV['lift gears']-EV['base gears']-keepout; web=web-add([EV[k] for k in('lift wheels','lift gears','red balls','blue balls')])-add([sweep(T_[k]+[0,0,dz],5.) for k in T_ for dz in(0,2.)]); print('web',[(round(q.volume()),np.round(q.bounding_box()).tolist()) for q in web.decompose()]); wheel=house+gd+gate+web; import split as sp_
sc_=(wheel^sp_.FRAME).rotate([90,0,0]).slice(5.3); fl_=(M.extrude(sc_,2.4).translate([0,0,5.3]).rotate([-90,0,0])^sp_.FRAME)-add([EV[k] for k in('lift wheels','lift gears','red balls','blue balls','base gears')])-add([sweep(T_[k]+[0,0,dz],5.) for k in T_ for dz in(0,2.)])-add([ycyl(UX,z,5.2,-30,30) for z in UC]); print('web filled out',round((fl_-wheel).volume()),np.round(fl_.bounding_box()).tolist()); wheel+=fl_; print('guide pieces after trim',[round(q.volume(),1) for q in gd.decompose()])
exec(open('wheelfix.py').read()); wfa_=clr_(add(wf_add)); print('brackets: gears take',round(add(wf_add).volume()-wfa_.volume(),1)); wheel=wheel-add(wf_cut)+wfa_; wheel=add([q for q in wheel.decompose() if q.volume()>60]); print('wheel house pieces',[round(q.volume()) for q in wheel.decompose()])
# tipping tower: forks for the dowels, zigzag castle stair up the back wall, balconies that turn each ball
def fstop(fb,z,sx):      # resting stop: the back of the counterweight leans on this block at 4 degrees
    m=xz(CS([[(3.4,-3.),(3.4,-7.9),(-2.53,-10.4),(-2.74,-13.4),(5,-13.4),(9.1,-8),(9.1,-3.)][::-1]]),7,9.4); m=m if m.volume()>0 else xz(CS([[(3.4,-3.),(3.4,-7.9),(-2.53,-10.4),(-2.74,-13.4),(5,-13.4),(9.1,-8),(9.1,-3.)]]),7,9.4)
    x_,s_=sx; return (m if s_>0 else m.mirror((1,0,0))).translate([x_,0,z])
tf=[bx(88)]; FS=[]; FK=[]; FP=[]      # each arm hangs in its own little fork, plugged into the back wall from the front
for i in range(4):
    x_,z_,s_=(XL if i%2==0 else XR),ZT-i*DZ,(1 if i%2==0 else -1); fb=lambda u0,u1,y0,y1,w0,w1:box(*sorted((x_+s_*u0,x_+s_*u1)),y0,y1,z_+w0,z_+w1)
    FK.append(fb(-3.5,9.1,7,9.4,-3.5,3.5)+fb(-3.5,9.1,16.6,19,-3.5,3.5)+fb(9,18,7,19,-3.5,3.5)+fb(11,16,18.9,23.4,-2.5,2.5)); FS.append(fstop(fb,z_,(x_,s_)))
    FP.append(fb(-3.7,18.12,-1,19.12,-3.62,3.62)+fb(-3.1,9.4,-1,9.7,-13.8,-3)+M.batch_hull([fb(8.88,18.12,-1,19.12,3.5,3.62),fb(13.4,13.6,-1,19.12,5.6,5.61)])+M.batch_hull([fb(10.92,16.08,18,23.6,-2.58,2.58),fb(13.4,13.6,18,23.6,3.7,3.71)]))
pins=add([ycyl(XL if i%2==0 else XR,ZT-i*DZ,1.03,5,22,24) for i in range(4)])
for i in range(5):
    x0,x1=(XL,XR) if i%2==0 else(XR,XL); z0,z1=ZT-i*DZ-4,ZT-(i+1)*DZ-4; ns=9; dx,dz=(x1-x0)/ns,(z1-z0)/ns
    for k_ in range(ns): xa,xb=sorted((x0+k_*dx,x0+(k_+1)*dx)); zt=z0+k_*dz; zl_=lambda x:max(z0+(x-x0)/dx*dz-9.,0); tf.append(M.hull_points(np.array([(x,y,z) for x in(xa-.01,xb+.01) for y in(17,23) for z in(zl_(x),zt)],float)) if zt>1 else M())      # smooth sloping soffit under each flight

for i in range(1,5):
    s_=1 if i%2 else -1; xb=(XR if s_>0 else XL)+s_*12.17; z=ZT-i*DZ; lo,hi=sorted((xb,xb+s_*1.8)); a,b=sorted((xb-s_*17,xb+s_*1.8))
    K7=.43; xo=xb+s_*1.8; yb_=[(13.5,10.) if i<3 else (18.5,15.6) if i==3 else (15.4,12.4),(13.5,10.) if i<3 else (20.5,17.6) if i==3 else (20.5,17.)]; xw_=[(109 if s_>0 else 55) if i<3 else 106.2 if s_>0 else 54.8]*2
    if i==4: xw_[1]=64.
    xzp=lambda P,y0,y1:xz(CS([P]) if CS([P]).area()>0 else CS([P[::-1]]),y0,y1); yzp=lambda P,x0,x1:M.extrude(CS([P]) if CS([P]).area()>0 else CS([P[::-1]]),x1-x0).transform([[0,0,1,x0],[1,0,0,0],[0,1,0,0]])
    tf.append(box(lo-.4,hi+.4,-6.8,6.8,z+26.6,z+28))
    for h_,(yo,yi),xw in zip((-1,1),yb_,xw_):
        zb_=z+3-K7*yo; tf.append(yzp([(-.01*h_,z+3),(h_*yo,zb_),(h_*yo,z+22),(h_*7,z+27),(-.01*h_,z+27)],lo,hi)); y0_,y1_=sorted((h_*yi,h_*yo)); tf.append(xzp([(xo,zb_),(xw-s_*1.5,zb_-K7*(abs(xo-xw)+1.5)),(xw-s_*1.5,z+22),(xo,z+22)],y0_,y1_))
        y0_,y1_=sorted((h_*4.8,h_*6.1)); tf.append(xzp([(xb-s_*17,z+10),(xb,z+10-K7*17),(xb,z+19),(xb-s_*17,z+19)],y0_,y1_)-add([xz(rarch(1.7,z+14.5,z+11.5,x=x),-9,9) for x in np.linspace(a+3.2,b-3.6,3)]))
tf.append(box(96,100.2,17,23,0,24))      # foot of the last stair flight
# tower base: raking plates carry the ring beam from leg to leg
tf+=[yzp([(-13,93.4),(24,109.2),(24,112),(-13,112)],55,58.2),xzp([(55,109.2),(78,99.3),(78,112),(55,112)],20.8,24),xzp([(86,99.3),(95,103.2),(103,99.8),(103,112),(86,112)],20.8,24),yzp([(-16,98.5),(1,105.8),(18,98.5),(18,112),(-16,112)],105.8,109)]
cat_w=add([sweep(np.c_[np.linspace(110,40,60),np.zeros(60),np.linspace(62.3,53.7,60)+dz],4.6) for dz in(0,1.5,3.)]); tf=add(tf)-cat_w-pins-add([M.extrude(rarch(1.25,ZT-i*DZ+22,ZT-i*DZ+14.5),6).rotate([90,0,90]).translate([(XR if i%2 else XL)+(1 if i%2 else -1)*13.07-3,y_,0]) for i in range(1,5) for y_ in(-3.3,0,3.3)])
cat_=run(np.c_[np.linspace(108.5,52,60),np.zeros(60),np.linspace(62.06,55.12,60)]); cat_+=M.extrude(CS([[(-6.4,56),(6.4,56),(6.4,71),(-6.4,71)]]),2.).transform([[0,0,1,106.5],[1,0,0,0],[0,1,0,0]])      # end wall: a ball knocked uphill cannot roll out of the back

tf-=add([sweep(T_[k],5.) for k in('p1','p2')]); from stairarm import arm as _arm
sw=[]
for i in range(4):
    A_=_arm(i>0,6.5); g_=[(0,0,0)]+[(x,y,z) for x in(-.7,.7) for y in(-.7,.7) for z in(-.7,.7)]
    for q in np.linspace(0,22,9):
        m_=A_.rotate([0,float(q),0]); m_=m_ if i%2==0 else m_.mirror((1,0,0)); sw+=[m_.translate([(XL if i%2==0 else XR)+d[0],d[1],ZT-i*DZ+d[2]]) for d in g_]
sw=add(sw); cat_=cat_-sw; tf-=sw; tw=(tw-sw)
for i in range(3): z_=ZT-DZ*i; tw=winface(tw,109 if i%2==0 else 55,1 if i%2==0 else -1,9.4 if i==0 else 7.4,z_+(8 if i==0 else 1.8),z_-(1 if i==0 else 5))
sills=[max(ZT-DZ*i-11.5,113.) for i in range(3)]
tw+=add([rl([(67.2,-15.3,z),(82,-15.3,z),(96.8,-15.3,z)]) for z in sills])
legs=box(56,104.5,-17.2,-13.8,86,112)-xz(rarch(20.6,87.6,60,x=80.6),-30,0)
tw+=legs+(xz(rarch(20.6,87.6,87.6,x=80.6,g=1.6)-rarch(20.6,87.6,60,x=80.6),-18.1,-17.1)^box(0,200,-30,0,88,200))+add([sill(80.6+q*21-1.4,80.6+q*21+1.4,-17.2,1.1,86.8,88.6)-xz(rarch(20.6,87.6,60,x=80.6),-30,0) for q in(-1,1)])
tw=tw-sw-keepout+tf+cat_-add(FP); fk_=add(FK); v_=fk_.volume(); fk_=fk_-pins-sw+add(FS)-pins; print('forks',round(v_),round(fk_.volume()),[round(q.volume()) for q in fk_.decompose()]); put('forks','stone',fk_)
# escalator bearings: split blocks, upper half is a separate cap
e_=202.; blk=inc(box(196.6,207.4,-16.2,16.2,-17,15.5)); pk=inc(M.cylinder(7.3,12.08,12.08,64).rotate([0,90,0]).translate([e_-3.65,0,0])+M.cylinder(30,8,8,48).rotate([0,90,0]).translate([e_-15,0,0])); up=inc(box(150,260,-40,40,0,60)); dw=inc(box(-60,260,-40,40,-60,0))
lowb=inc(box(-11,-6.6,-15,15,-16,9)).trim_by_plane([0,0,1],FL); lp=inc(M.cylinder(40,3.7,3.7,48).rotate([0,90,0]).translate([-30,0,0])); upl=inc(box(-60,60,-40,40,0,60))
mid=inc(box(93.1,95.9,-15,15,-17,0))-inc(M.cylinder(20,3.7,3.7,48).rotate([0,90,0]).translate([85,0,0]))
bol=lambda x,y,z0,z1:inc(cyl(1.05,z0,z1,x=x,y=y,n=20)); bolt=M()      # the cut along the shaft line splits the bearing seats, no caps or bolts
stair=(stair-blk-lowb)+(blk^dw)-pk+(box(103.5,116,-71,-43,0,70)-blk-pk-EV['camshaft'])+(lowb^inc(box(-60,60,-40,40,-60,0)))-lp+mid-bolt
caps=((blk^up)-pk)+((lowb^upl)-lp)-bolt; walk=(f^inc(box(196.8,207.2,-17.4,17.4,15.3,45)))-slots-al4-EV['pistons']; caps=(caps-al4)+walk; cp_=caps.decompose(); loose_=add([q for q in cp_ if q.volume()<600]); caps=add([q for q in cp_ if q.volume()>=600]); stair=stair-caps
stair-=inc(box(196.3,207.7,-16.5,16.5,-.2,40))
C0=np.array([113.,-57.,0]); aop=[(180,6.9,1),(84,7.2,1),(134.5,2.4,0)]+[(235.3+49.5*i,4.2,0) for i in range(4)]
ro=cyl(15,103.4,105.2,n=96)+cyl(14.6,105,126,n=96)-cyl(12.4,103,130,n=96)-add([M.extrude(rarch(a,117,106.2 if not o else 100),30).rotate([90,0,90]).rotate([0,0,float(t)]) for t,a,o in aop])
ro+=add([(M.extrude(rarch(a,117,117,g=1.1)-rarch(a,117,116),15.1).rotate([90,0,90])-cyl(14,0,200)).rotate([0,0,float(t)]) for t,a,o in aop])
ro+=cring(14.6,15.4,125,126.4)-cyl(12.4,120,130,n=96)+cring(15.4,16,126.6,128)-cyl(12.4,120,130,n=96)+((M.sphere(14.2,96)-(M.sphere(12.6,96)^cyl(13,-20,11.,n=96))-cyl(6.1,10.9,13.9,.1,n=96)).trim_by_plane([0,0,1],0)).translate([0,0,128])
ro+=add([((M.cylinder(1.4,14.9,14.9,96).translate([0,0,-.7]).rotate([90,0,0])-M.sphere(13.6,64)).trim_by_plane([0,0,1],0)).rotate([0,0,float(a)]) for a in(0,45,90,135)]).translate([0,0,128])+cyl(3.,142,144,n=32)+cyl(1.6,143.5,146,n=24)+M.sphere(1.9,24).translate([0,0,147])
yard=box(104.2,127.4,-76.6,-38.4,103.35,105.2)+box(103.8,128,-77,-38,103.35,104.1); p2l=T_['p2'][:90]; far=lambda x,y:np.hypot(p2l[:,0]-x,p2l[:,1]-y).min()>7.6
for A,B in(((105.2,-75.6),(126.4,-75.6)),((126.4,-75.6),(126.4,-39.4)),((126.4,-39.4),(105.2,-39.4)),((105.2,-39.4),(105.2,-41.4)),((105.2,-75.6),(105.2,-73.4))):
    nn_=max(1,int(np.hypot(B[0]-A[0],B[1]-A[1])/2.)); pt_=[(A[0]+(B[0]-A[0])*i/nn_,A[1]+(B[1]-A[1])*i/nn_) for i in range(nn_+1)]; ok_=[far(*p) for p in pt_]; i=0
    while i<=nn_:
        j=i
        while j<nn_ and ok_[i] and ok_[j+1]: j+=1
        if ok_[i] and j>i: yard+=rl([(*pt_[i],105.2),(*pt_[j],105.2)])
        i=j+1
ro=clear('rotunda',(ro.translate(C0.tolist())+yard)-add([sweep(T_[k],5.) for k in('p1','p2')]),skip=('blue balls','camshaft','bought parts'))+loose_-blk-caps-stair; put('rotunda','stone',ro)
put('bearing caps','stone',caps)
stair-=al4
# terraces on the wheel house: one on the crown of the top drum, one on the shoulder of the middle drum, overlooking the road
from shapely.geometry import box as sbox,LineString,Point
from shapely.geometry.polygon import orient
def csp(g): g=[g] if g.geom_type=='Polygon' else list(g.geoms); return CS([[tuple(map(float,c)) for c in list(orient(q).exterior.coords)[:-1]] for q in g])
def tcourse(n):      # (inset, height, depth below the floor) of each thin slice: a slope of 1.35 mm, then an upright face of .8
    o=[]; d=0.; q=0.
    for i in range(max(3,int(n*.55))):
        for k in range(5): d+=.27; q+=.27; o.append((d,.27,q))
        q+=.8; o.append((d,.8,q))
    return o
def terrace(poly,z,rail=lambda x,y:True,n=8):      # floor on stepped corbels, balustrade along its free edges
    m=[M.extrude(csp(poly.buffer(.5)),1.2).translate([0,0,z-1.2])]+([M.extrude(csp(poly.buffer(.5-d_)),h_+.01).translate([0,0,z-1.2-q_]) for d_,h_,q_ in tcourse(n) if poly.buffer(.5-d_).area>8])
    e=poly.buffer(-.9).exterior; N=int(e.length/2.5); pt=[e.interpolate(i/N,normalized=True).coords[0] for i in range(N+1)]
    for i,(a,b) in enumerate(zip(pt,pt[1:])):
        if not(rail(*a) and rail(*b)): continue
        big_=i%5==0; m+=[cyl(1. if big_ else .55,z-.2,z+(5.2 if big_ else 4),n=12,x=float(a[0]),y=float(a[1]))]; m+=([M.batch_hull([cyl(r,z+h,z+h+t_,n=10,x=float(q[0]),y=float(q[1])) for q in(a,b)]) for r,h,t_ in((.8,3.5,1.),(.8,-.1,.7))])
    return add(m)
t1=terrace(sbox(-69,-12.2,-43,23.6),205)+box(-69+3,-46,-9.4,20.8,190,204)-disc(164,38.4,-30,40)
pl=LineString(T_['p1'][T_['p1'][:,2]>112][:,:2]); lv=T_['p1'][(T_['p1'][:,2]>118)&(T_['p1'][:,2]<135)]; pl=LineString(lv[:,:2])
from shapely.ops import unary_union
from shapely.geometry import Polygon
def shadow(m,z0,z1,g):      # outline of everything that moves (or guides a ball) between two heights, plus a running gap
    return unary_union([Polygon(q).buffer(0) for q in (m^box(-130,-60,-30,40,z0,z1)).project().to_polygons() if len(q)>2]).buffer(g)
F2=131.8; mv=add([EV[k] for k in('lift wheels','lift gears','red balls')])
ter2=sbox(-118,-17,-88.5,25).difference(pl.buffer(5.6)).difference(shadow(mv,F2-1.4,F2+5.6,1.)).difference(shadow(gd,F2,F2+5.6,.2))
ter2=ter2.buffer(-1.6).buffer(1.6); ter2=max(ter2.geoms,key=lambda g:g.area if g.centroid.x>-113 else 0) if ter2.geom_type!='Polygon' else ter2
t2=terrace(ter2,F2,n=14)-M.extrude(csp(shadow(mv,F2-12,F2+6,1.)),7.4).translate([0,0,F2-14+5.2]).trim_by_plane([0,0,-1],-(F2-1.3)) if 0 else terrace(ter2,F2,n=14)
t2-=add([ycyl(UX,z,32.4,6.,19.,128)+ycyl(UX,z,30.4,-7.2,6.2,128)+ycyl(UX,z,35.2,-4.7,4.7,128) for z in(104,164)])
wheel=wheel-(M.extrude(csp(ter2.buffer(.55)),40).translate([0,0,F2])-gd-pier)      # the drum's shoulder is cut back to the balcony floor
print('t1',t1.num_tri(),round(t1.volume()),flush=True); print('t2',t2.num_tri(),round(t2.volume()),flush=True); print('terraces mm2',round(26*35.8),round(ter2.area),np.round(ter2.bounds).tolist())
wheel=wheel+clear('terraces',t1+t2-add([sweep(c,4.85) for c in T_.values()]))
wheel-=pxz([(-72.6,190),(-72.6,204.35),(-57.6,198.3),(-57.6,190)],5.7,16.2)      # crown of the top drum: the ceiling rises to its open edge
exec(open('vaults.py').read())
exec(open('backwall.py').read())
ex=T_['p1'][:40]; exit_=add([M.batch_hull([M.sphere(4.05,32).translate(u.tolist()),M.sphere(4.05,32).translate(v.tolist())]) for u,v in zip(ex,ex[1:])])+(sweep(ex,4.7,24)^box(2.5,8,-26,-15,149.5,160))
SLV=box(-35,-32.5,6.9,7.85,3.2,34.6)+box(-90.05,-89,-42.4,-39.7,-1,10.2)+box(-45.7,-44.8,-6,-4.3,45.5,54.8)      # slivers left by the gear clearances
LB=box(-98.2,-90.9,-62.4,-51.6,8,17.8); print('under the landing: moving parts %.1f mm3'%(LB^mech).volume(),(LB^mech).bounding_box())
LB=add([M.hull_points(np.array([(x,-57+q*y,z) for x in(-98.3,-90.7) for y,z in((6.2,11.9),(6.2,18.2),(0.,17.8),(0.,18.2))],float)) for q in(-1,1)])-mech      # the landing's floor rises from both sides like a small vault
big=[q for q in (add([keep,tw,stair-slots,wheel,add(FORK),LB])-exit_-SLV).decompose() if q.volume()>20]; P[:]=[p for p in P if p['n']!='vaults']; exec(open('handfix.py').read()); put('vaults','stone',vault); put('castle','stone',add(big)); [print('   piece %.0f mm3'%q.volume(),np.round(q.bounding_box(),0).tolist()) for q in sorted(big,key=lambda q:-q.volume())]
# ---- rock: one spire behind the keep, broken cliffs at the feet
def cliff(L): return add([rock(r,FL-2,z,sd,flare=fl,nt=64 if r>10 else 40,dz=1.8,waist=.05).translate([x,y,0]) for x,y,r,z,sd,fl in L])
spire=[(-3,58,10,244,201,.5),(6,55,9.5,228,231,.5),(-9,53,8.5,210,232,.5),(13,58,9,204,203,.4),(-17,58,9,186,202,.4),(3,47,6.5,150,233,.4),(20,52,7,150,234,.4),(-23,52,7,128,235,.4),(-29,59,8,104,204,.3),(29,59,8,84,205,.3),(-40,58,7,46,206,.3),(41,58,6,34,207,.3)]
feet=[(116,-38,12,26,211,.3),(122,-55,9,6,212,.3),(104,-34,8,2,213,.3),(121,-18,8,46,214,.3),(120,2,8,20,215,.3),(118,22,8,34,216,.3),(108,48,11,58,217,.3),(92,52,8,24,218,.3),(-117,-22,7,-6,222,.3),(-120,20,7,14,223,.3),(-112,48,11,72,224,.3),(-97,52,8,30,225,.3),(-122,36,6,32,226,.3),(-79,54,7,-2,227,.3),(-88,-58,9,-12,228,.3),(-30,-58,8,-24,229,.3),(35,-58,8,-16,230,.3),(100,-58,9,-8,231,.3),(66,48,7,4,232,.3),(-60,52,6,-14,233,.3)]
print('piers on rock',np.round(PR).tolist())
feet=[f for f in feet if all(np.hypot(f[0]-u,f[1]-v)>15 for u,v,_ in PR)]+[(u,v,13.5,z,240+i,.35) for i,(u,v,z) in enumerate(PR)]; nofix={(u,v) for u,v,_ in PR}
feet=[(x,y,r,z,*q) if (x,y) in nofix else (min(max(x,-125+1.3*r),127-1.3*r),min(max(y,-76+1.3*r),68-1.3*r),r,z,*q) for x,y,r,z,*q in feet if z>5]; spire=[]; feet=[]
if 0: rk=(cliff(spire+feet).trim_by_plane([0,0,1],FL)^box(*BX,FL,400))-add([sweep(c,8.4) for c in T_.values()]); pass
g=np.random.default_rng(5)
def pine(x,y,z,s): return cyl(.45,z-2,z+s*2.2,n=8,x=x,y=y)+add([M.batch_hull([cyl(s*q,z+s*k,z+s*k+.4,n=9,x=x+dx*s,y=y+dy*s),cyl(.3,z+s*k-.6*s*q,z+s*k,n=6,x=x+dx*s,y=y+dy*s),M.sphere(s*q*.45,8).translate([x+dx*s,y+dy*s,z+s*k+.5*s*q])]) for q,k,dx,dy in((1.,1.4,.35,0),(.8,2.0,-.35,.2),(.55,2.6,.1,-.1))])
put('trees','leaf',add([pine(x+g.uniform(-.5,.5)*r,y+g.uniform(-.6,.3)*r,z-.6,g.uniform(1.9,3.2)) for x,y,r,z,*_ in spire+feet for k_ in range(2) if z>-10 and not((x,y) in nofix and k_)]))
x0,x1,y0,y1=BX; ZL=-18.; SP=-9.
hol=add([box(-125,-66,-70.5,-46,-9,3),box(-118.9,-111.1,-48,-25,-9,3),box(-92,-52,-4.3,14.4,-9,3),box(59,67,-12,12,-9,3),cyl(10.4,-9,5)])
tray=box(*BX,BF-3,BF)+add([box(x,x+w,y,y+8,BF,SP) for x,w in((x0,8),(-45,8),(40,8),(x1-8,8)) for y in(y0,y1-8)])
lid=box(*BX,-3,0)-hol+(box(*BX,SP,-2.9)-box(x0+3,x1-3,y0+3,y1-3,-20,0))+add([box(x,x+8,y,y+8,SP,-2.9) for x in(x0,x1-8) for y in(y0,y1-8)])
lid-=box(-125.2,-118,-70.5,-45,-9.5,1); tray,lid=clear('tray',tray,200),clear('lid',lid,200)      # notch: the camshaft's foot lifts straight out
def seat(bl,bore,z):      # one block cut at the shaft line: lower half in the tray, upper half hanging from the lid
    global tray,lid
    a,b=bl; tray+=box(*a,*b,BF,z)-bore; lid+=box(*a,*b,z,-2.9)-bore
for x in(-107,-52,53): seat(((x-2.2,x+2.2),(-6,6)),xcyl(0,ZL,2.7,x-9,x+9),ZL)
for x in(-38,34): seat(((x-5.2,x+5.2),(-15,15)),xcyl(0,ZL,12.08,x-3.65,x+3.65,64)+xcyl(0,ZL,8,x-9,x+9),ZL)
for y,z in((-19.663,-14.345),(-36.626,-3.749)):
    for xa,xb in((-121.2,-118.8),(-111.2,-108.8)): seat(((xa,xb),(y-3.2,y+3.2)),xcyl(y,z,1.05,-121.05,-108.95,24),z)
for ya,yb in((-11.8,-8.2),(16.2,20.8)): tray+=box(-77,-67,ya,yb,BF,-3)-ycyl(UX,-3,2.2,-20,30)
lid-=ycyl(UX,-3,2.2,-11.8,-7.9)+ycyl(UX,-3,2.2,14,21.2)
lid-=cyl(14.95,-9,9,n=96)      # the screw's bearing ring is its own piece now: a collar that drops into a round hole, a flat on one side stops it turning
lid+=box(-16,16,-16,-14.05,-3,0)^cyl(15.2,-3,0,n=96); RING=cyl(16.2,0,6,n=96)+(cyl(14.8,-3,.01,n=96)-box(-16,16,-16,-13.9,-9,0))-cyl(12.08,-1,9,n=96)-cyl(10.4,-9,9,n=96); print('ring wall at the flat %.2f'%(13.9-12.08))
tray+=bx(18)+bx(19); lid+=add([box(68,84,y-3,y+3,-6.8,-2.9) for y in(-14,26)])
tray+=inc(M()) + box(-123,-120,-62,-52,BF,-6.4-0.) - inc(M.cylinder(60,3.7,3.7,48).rotate([0,90,0]).translate([-60,0,0]))
dow=add([cyl(1.05,-15.2,-2.8,x=x,y=y,n=20) for x in(x0+4,x1-4) for y in(y0+4,y1-4)]); tray-=dow; lid-=dow
put('tray','base',tray); put('lid','lid',lid); put('screw ring','cap',RING); print('ring in lid %.3f'%(RING^lid).volume())
print('box pieces',[(round(q.volume()),np.round(q.bounding_box()).astype(int).tolist()) for m_ in(tray,lid,caps) for q in m_.decompose()]); print('tray/lid overlap %.2f'%(tray^lid).volume())
fb_=(add([e for k,e in EV.items() if k!='arms'])+sw+add([sweep(c,4.3) for c in T_.values()])+add([sweep(g_+[0,0,dz],4.7) for c in T_.values() for g_ in(c[:48],c[-48:]) for dz in(0,1.5)])+add([e for k,e in EV.items() if 'balls' in k])+cat_w+pins+add(FP)).to_mesh(); np.savez('../out/forbid.npz',v=np.asarray(fb_.vert_properties)[:,:3],f=np.asarray(fb_.tri_verts))
json.dump(dict(parts=P,balls=dict(A=dict(dur=D['A']['dur'],p=D['A']['p']),B=dict(dur=D['B']['dur'],p=D['B']['p'])),per=dict(A=D['per'],B=D['TB']),routes={k:np.round(c[::4],1).tolist() for k,c in T_.items()}),open('../style/castle.json','w')); print('MB',os.path.getsize('../style/castle.json')/1e6,'castle pieces',len(big),'%.0fs'%(time.time()-t0))
al_=add([sweep(c,4.05,skip=(2,3)) for c in T_.values()])
for n,q in(('columns',cols),('vaults',vault),('castle',add(big))): x=q^al_; print(n,'in ball paths %.1f mm3'%x.volume(),flush=True)
x=add(big)^al_; print('  where',[(round(q.volume(),1),np.round(q.bounding_box(),1).tolist()) for q in x.decompose() if q.volume()>.3][:8])
