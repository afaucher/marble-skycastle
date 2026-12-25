"""Sky-castle style study at machine scale (mm). Real, printable geometry: rock pillars, brick walls, arches, bridges for an 8 mm ball."""
import numpy as np, trimesh, json, base64, sys, os
from manifold3d import Manifold as M, Mesh, CrossSection as CS, OpType
from entry_rig import cyl, box, tm
A=OpType.Add; rng=np.random.default_rng(7)
add=lambda L:M.batch_boolean([m for m in L if m is not None],A) if L else M()
JW,JD=.5,.4                                   # joint width and depth
RING,PROUD,HOOD=2.4,.6,.8                     # arch ring depth, how far it stands out, hood moulding
T,IN=7.2,5.2                                  # bridge half width, half width of the ball trough
def xz(cs,y0,y1): return M.extrude(cs,y1-y0).transform([[1,0,0,0],[0,0,1,y0],[0,1,0,0]]).__class__ and M.extrude(cs.mirror((1,0)),y1-y0).rotate([90,0,180]).translate([0,y0,0])
def lancet(a,zs,zb,k=3.41,x=0,grow=0.):      # two-centred pointed arch: k=3.41 meets at 45 deg, so it prints unsupported
    R=k*a+grow; c=k*a-a; t=np.linspace(0,np.arccos(c/R),14); z=R*np.sin(t); w=R*np.cos(t)-c
    p=[(x+a+grow,zb)]+[(x+u,zs+v) for u,v in zip(w,z)]+[(x-u,zs+v) for u,v in zip(w[-2::-1],z[-2::-1])]+[(x-a-grow,zb)]
    return CS([p])
rise=lambda a,k=3.41:np.sqrt((k*a)**2-(k*a-a)**2)
def courses(z0,z1,c0,c1):                     # course heights shrink going up, which makes a wall look taller
    z=[z0]
    while z[-1]<z1: f=(z[-1]-z0)/max(z1-z0,1e-6); z.append(z[-1]+round((c0+(c1-c0)*f)/.2)*.2)
    return z
def flat_bricks(x0,x1,z0,z1,y,c0,c1,ln=2.1):   # joints cut in a face at y (both sides of it)
    out=[]; Z=courses(z0,z1,c0,c1)
    for i,(a,b) in enumerate(zip(Z[:-1],Z[1:])):
        out.append(box(x0,x1,y-JD,y+JD,a-JW/2,a+JW/2)); h=b-a; x=x0-(i%2)*h*ln/2-rng.random()*h*.3
        while x<x1:
            x+=h*ln*rng.uniform(.8,1.2)
            if x0<x<x1: out.append(box(x-JW/2,x+JW/2,y-JD,y+JD,a,b))
    return out
def round_bricks(R,z0,z1,c0,c1,ln=2.1):
    out=[]; Z=courses(z0,z1,c0,c1)
    for i,(a,b) in enumerate(zip(Z[:-1],Z[1:])):
        out.append(cyl(R+2,a-JW/2,a+JW/2,n=72)-cyl(R-JD,a-1,a+1,n=72)); n=max(6,int(2*np.pi*R/((b-a)*ln)))
        for j in range(n): out.append(box(R-JD,R+2,-JW/2,JW/2,a,b).rotate([0,0,360*(j+(i%2)/2+rng.uniform(-.1,.1))/n]))
    return out
def arch_face(a,zs,zb,x,y,s,keys=True):       # edgework standing out from the face at y, s = outward sign
    lo=lambda g:lancet(a,zs,zs,x=x,grow=g); y1=y+s*PROUD; y2=y+s*(PROUD+.5); f=lambda cs,u,v:xz(cs,min(u,v),max(u,v))
    ring=f(lo(RING)-lancet(a,zs,zs-1,x=x),y-s*.6,y1); hood=f(lo(RING+HOOD)-lo(RING),y-s*.6,y2); R=3.41*a; c=R-a; L=R*np.arccos(c/R); n=max(3,int(round(L/3.0))); cut=[]
    for sg in(-1,1):
        for i in range(1,n):
            t=np.arccos(c/R)*i/n; cut.append(box(R-1,R+RING-.05,-3,3,-JW/2,JW/2).translate([0,0,0]).rotate([0,-np.degrees(t),0]).translate([-c,0,zs]).__xor__(M.cube([400,400,400],True)) if sg>0 else box(-R-RING+.05,-R+1,-3,3,-JW/2,JW/2).rotate([0,np.degrees(t),0]).translate([c,0,zs]))
    cut=add(cut).translate([x,y1+s*(3-JD),0]) if cut else M(); top=zs+rise(a)
    key=M.batch_hull([box(x-1.1,x+1.1,min(y-s*.6,y2),max(y-s*.6,y2),top-.1,top),box(x-1.7,x+1.7,min(y-s*.6,y2),max(y-s*.6,y2),top+RING+1.6,top+RING+1.8)]) if keys else M()
    imp=add([M.batch_hull([box(x+q*(a+1.5)-1.7,x+q*(a+1.5)+1.7,min(y,y+s*.05),max(y,y+s*.05),zs-2,zs),box(x+q*(a+1.5)-1.7,x+q*(a+1.5)+1.7,min(y,y2),max(y,y2),zs-.9,zs)]) for q in(-1,1)])
    return ring-cut+hood+key+imp
def merlons(x0,x1,y0,y1,z,w=4.,g=3.,h=2.6):
    n=max(1,int((x1-x0+g)//(w+g))); p=(x1-x0+g)/n; return [M.batch_hull([box(x0+i*p,x0+i*p+p-g,y0,y1,z-.3,z+h-.5),box(x0+i*p+.4,x0+i*p+p-g-.4,y0+.4,y1-.4,z+h-.5,z+h)]) for i in range(n)]
def shear(m,sl): return m.transform([[1,0,0,0],[0,1,0,0],[-sl,0,1,0]])
def bridge(L,zd,sl,bays,ground,pier=8.,ends=(0,0),c=(2.4,2.0),cb=None,path=None):
    """deck floor height zd at x=0 falling by sl; ends: 0 = pier to the ground, 1 = springs from a wall on a 45 deg corbel"""
    b=(L-pier)/bays; a=(b-pier)/2; X=[pier/2+b*(i+.5) for i in range(bays)]; zs=[zd-sl*x-3.2-RING-rise(a) for x in X]; g=min(ground)
    w=box(0,L,-T,T,g,zd+20)-shear(box(-5,L+5,-T-1,T+1,zd,zd+60),sl)
    w-=add([xz(lancet(a,z,g-1,x=x),-T-1,T+1) for x,z in zip(X,zs)])
    for e,x,sg in((0,0,1),(1,L,-1)):
        if ends[e]: z=zs[0 if e==0 else -1]; w-=xz(CS([[(x-sg*1,g-1),(x+sg*(pier+1),g-1),(x+sg*(pier+1),z-1),(x+sg*pier,z-1),(x,z-1-pier),(x-sg*1,z-1-pier)][::sg]]),-T-1,T+1)
    w-=add(flat_bricks(0,L,g,zd+2,T,*c)+flat_bricks(0,L,g,zd+2,-T,*(cb or c)))
    deck=shear(add([box(0,L,-T,T,zd-1.2,zd)]+[M.batch_hull([box(0,L,s*T-.01,s*T+.01,zd-2.2,zd-2),box(0,L,min(s*T,s*(T+.9)),max(s*T,s*(T+.9)),zd-1.1,zd)]) for s in(-1,1)]+[box(0,L,min(s*IN,s*T),max(s*IN,s*T),zd-1,zd+4.4) for s in(-1,1)]+[m for s in(-1,1) for m in merlons(1,L-1,min(s*IN,s*T),max(s*IN,s*T),zd+4.4)]+[cyl(1,0,L,n=16).rotate([0,90,0]).translate([0,s*3,zd+.5]) for s in(-1,1)]),sl)
    m=add([w,deck]+[arch_face(a,z,g,x,s*T,s) for x,z in zip(X,zs) for s in(-1,1)])
    # squared pier feet are left plain: they sink into the rock
    if path:
        m=m.refine_to_length(6.); m=m.warp_batch(lambda V:path(np.asarray(V)))
    return m
def rock(r,z0,z1,seed,flare=.25,nt=100,dz=1.3,waist=.12,lean=(0,0)):
    """sandstone pillar: flat joint faces, vertical cracks, flat beds; nothing overhangs past 45 deg"""
    g=np.random.default_rng(seed); th=np.linspace(0,2*np.pi,nt,endpoint=False); Z=np.arange(z0,z1+dz/2,dz); H=z1-z0; m=g.integers(6,9)
    an=np.sort((np.arange(m)+g.uniform(-.3,.3,m))*2*np.pi/m); d=r*g.uniform(.82,1.05,m); cr=g.uniform(0,2*np.pi,7); cw=g.uniform(.03,.06,7); cd=g.uniform(.05,.13,7)*r
    beds=[z0]
    while beds[-1]<z1: beds.append(beds[-1]+g.uniform(4,15))
    R=np.zeros((len(Z),nt)); off=g.normal(0,.035*r,(len(beds)+1,m)); amp=g.uniform(.2,1,(len(beds)+1,7))
    for i,z in enumerate(Z):
        k=np.searchsorted(beds,z,'right'); f=(z-z0)/H; co=np.cos(th[:,None]-an[None]); q=np.where(co>.05,(d+off[k])[None]/np.maximum(co,.05),1e9); rr=np.minimum(q.min(1),r*1.18)
        for c,w,p,am in zip(cr,cw,cd,amp[k]): dl=np.abs((th-c+np.pi)%(2*np.pi)-np.pi); rr=rr-p*am*np.exp(-(dl/w)**2)
        rr=rr*(1+flare*(1-f)**4-waist*np.sin(np.pi*min(1,f*1.05))**2); e=min(abs(z-b) for b in beds); R[i]=rr-(.7 if e<dz*.55 else 0)+g.normal(0,.10,nt)
    for i in range(1,len(Z)): R[i]=np.minimum(R[i],R[i-1]+dz*.95)
    x=R*np.cos(th)+(lean[0]*(Z-z0)/H)[:,None]; y=R*np.sin(th)+(lean[1]*(Z-z0)/H)[:,None]
    V=np.c_[x.ravel(),y.ravel(),np.repeat(Z,nt)]; V=np.r_[V,[[0,0,z0],[lean[0],lean[1],Z[-1]+.5]]]; F=[]; N=len(Z)
    i,j=np.meshgrid(np.arange(N-1),np.arange(nt),indexing='ij'); a=(i*nt+j).ravel(); b=(i*nt+(j+1)%nt).ravel(); F=np.r_[np.c_[a,b,b+nt],np.c_[a,b+nt,a+nt]]
    j=np.arange(nt); F=np.r_[F,np.c_[np.full(nt,N*nt),(j+1)%nt,j],np.c_[np.full(nt,N*nt+1),(N-1)*nt+j,(N-1)*nt+(j+1)%nt]]
    o=M(Mesh(V.astype('f4'),F.astype('u4'))); assert o.status().name=='NoError',o.status(); return o
def bush(x,y,z,s,g):                           # tree: a few stacked blobs with cone undersides
    return add([M.batch_hull([M.sphere(s*q,10).translate([x+dx,y+dy,z+s*1.1+dz]),cyl(.35,z-1.,z,n=8,x=x,y=y)]) for q,dx,dy,dz in((.8,0,0,0),(.55,s*g.uniform(-.8,.8),s*g.uniform(-.8,.8),s*.5))])
def slit(R,z,h,ang,w=1.1): return M.extrude(lancet(w,z+h-rise(w),z),2*R).rotate([90,0,90]).rotate([0,0,ang])
def turret(R,z0,z1,roof,corbel=0,c=(2.0,1.6),win=()):
    """round tower; corbel>0: it grows out of a cliff or wall on a cone of that height"""
    s=cyl(R,z0,z1,n=72); top=R+1.3
    if corbel: s+=cyl(max(.6,R-corbel),z0-corbel,z0,R,n=72)
    s-=add(round_bricks(R,z0+.01,z1-1,*c)); s+=cyl(R,z1-3.6,z1-2.3,top,n=72)+cyl(top,z1-2.3,z1-.6,n=72); n=max(6,int(2*np.pi*top/4.4))
    s+=add([box(R-.3,top,-.7,.7,0,1.3).__xor__(M.cube([99]*3,True)).translate([0,0,z1-4.6]).rotate([0,0,360*i/n]) for i in range(0)])
    if roof: q=cyl(top+.9,z1-.6,z1-.6+roof,.15,n=48); q-=add([(cyl(R+4,z,z+.45,n=48)-cyl(max(.1,(top+.9)*(1-(z-z1+.6)/roof)-.35),z-1,z+1,n=48)) for z in np.arange(z1+1,z1+roof*.8,1.8)]); r=q+cyl(.6,z1+roof-2.5,z1+roof+2,n=10)
    else: s=s-cyl(R-1.3,z1-1.5,z1+9,n=72)+(add([box(R-1.5,top,-1.5,1.5,z1-.7,z1+1.9).rotate([0,0,360*i/max(5,int(2*np.pi*top/5.2))]) for i in range(max(5,int(2*np.pi*top/5.2)))])^cyl(top,0,999,n=72)); r=None
    for z,h,ang in win:
        o=M.extrude(lancet(.8+.7,z+h-rise(.8),z-.7),R+.5)-M.extrude(lancet(.8,z+h-rise(.8),z),99); s=s+(o.rotate([90,0,90]).rotate([0,0,ang])-cyl(R-1,0,999))-(slit(R,z,h,ang,.8)-cyl(R-2,0,999))
    return s,r
def gate(w,z0,z1,pz,c=(2.2,1.8)):              # square gatehouse a bridge runs through along x; pz = deck floor
    s=box(-w,w,-w,w,z0,z1); a=6.4; cr=pz+17; zs=cr-rise(a); 
    g=flat_bricks(-w,w,z0,z1,w,*c)+flat_bricks(-w,w,z0,z1,-w,*c); s-=add(g)+add(flat_bricks(-w,w,z0,z1,w,*c)+flat_bricks(-w,w,z0,z1,-w,*c)).rotate([0,0,90])
    s+=add([box(x-(1.9 if i%2 else 1.2),x+(1.9 if i%2 else 1.2),y-(1.2 if i%2 else 1.9),y+(1.2 if i%2 else 1.9),z+.25,z+2.75)^box(-w-.4,w+.4,-w-.4,w+.4,0,999) for i,z in enumerate(np.arange(z0,z1-3,3.)) for x in(-w,w) for y in(-w,w)])   # corner stones
    s-=xz(lancet(a,zs,pz),-w-9,w+9).rotate([0,0,90]); s+=add([arch_face(a,zs,pz,0,sg*w,sg) for sg in(-1,1)]).rotate([0,0,90])
    s+=M.batch_hull([box(-w,w,-w,w,z1-3,z1-2.9),box(-w-1.4,w+1.4,-w-1.4,w+1.4,z1-1.5,z1)]); s+=add([m.rotate([0,0,q]) for q in(0,90,180,270) for m in merlons(-w-1.4,w+1.4,w-.4,w+1.4,z1,3.4,2.6)])
    s+=add([cyl(1,-w-.5,w+.5,n=16).rotate([0,90,0]).translate([0,y,pz+.5]) for y in(-3,3)]); return s
def screw():
    import entry_rig as e; k=(e.ZF,e.ZE); e.ZF,e.ZE=32.,152.; m=e.screw(); e.ZF,e.ZE=k; return m
def sample():                                  # one bridge bay to print: coarse bricks in front, fine at the back
    return bridge(46.,58.,.0,1,(0,),c=(1.6,1.6),cb=(2.4,2.4))+box(-2,48,-11,11,0,2)
