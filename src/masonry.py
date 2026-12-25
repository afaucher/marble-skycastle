# Six castle details: as they are now, and as a mason would carry them. Wall front face at y=0, stone projects to -y. mm at machine scale.
import json,base64
from style import *
import manifold3d as mf
rarch=lambda a,zs,zb,x=0,g=0.,n=20:(lambda t:CS([[(x+a+g,zb)]+[(x+(a+g)*np.cos(q),zs+(a+g)*np.sin(q)) for q in t]+[(x-a-g,zb)]]))(np.linspace(0,np.pi,n))
def parch(a,zs,zb,x=0,g=0.): return rarch(a,zs,zb,x=x,g=g)      # round, as in the reference picture
def parch_pointed(a,zs,zb,x=0,g=0.):      # two-centred arch, a little pointed: never flatter than about 62 degrees from upright at the top
    R=1.9*a+g; c=.9*a; t=np.linspace(0,np.arccos(c/R),14); p=[(R*np.cos(u)-c,R*np.sin(u)) for u in t]; return CS([[(x+a+g,zb)]+[(x+u,zs+v) for u,v in p]+[(x-u,zs+v) for u,v in p[-2::-1]]+[(x-a-g,zb)]])
yz=lambda P,x0,x1:M.extrude(CS([P]) if CS([P]).area()>0 else CS([P[::-1]]),x1-x0).transform([[0,0,1,x0],[1,0,0,0],[0,1,0,0]])
wall=lambda w=26,h=40:box(-w/2,w/2,0,5,0,h)
def band(z,p,h,s=1.25,x0=-13,x1=13): return yz([(.2,z-p*s*.75),(0,z-p*s*.75),(-p,z),(-p,z+h),(0,z+h+p*.9),(.2,z+h+p*.9)],x0,x1)      # string course: splayed bed below, weathered top
def corbel(x,z,p,n,w,h):      # n courses of splayed stones, each reaching a little further out; z = top
    o=[]
    for i in range(n):
        a,b=p*i/n,p*(i+1)/n; z0=z-h*(n-i); k=.35*h; o.append(yz([(1,z0-.01),(-a,z0-.01),(-b,z0+h-k),(-b,z0+h),(1,z0+h)],x-w/2-.12*i,x+w/2+.12*i))
    return add(o)
def table(z,p,n,h,xs,w,gap,x0=-13,x1=13):      # corbel table: corbels joined by little arches that carry the slab above
    ar=yz([(1,z),(-p,z),(-p,z+gap*.95+1.2),(1,z+gap*.95+1.2)],x0,x1)-add([xz(parch((b-a-w)/2-.12*n,z-.02,z-1,x=(a+b)/2),-p-1,-.01) for a,b in zip(xs,xs[1:])]); return add([corbel(x,z,p,n,w,h) for x in xs])+ar
def rails(z,y,x0=-12.4,x1=12.4): 
    xs=np.linspace(x0,x1,9); return add([cyl(.95 if i%4==0 else .6,z,z+(5.4 if i%4==0 else 4.4),n=14,x=float(x),y=y) for i,x in enumerate(xs)]+[box(x0,x1,y-.75,y+.75,z+3.8,z+4.8)])
mer=lambda z,y0,y1:add([box(x-2.3,x+2.3,y0,y1,z,z+4.6) for x in(-10.7,-3.57,3.57,10.7)])
S={}
S['String course']=(wall()+box(-13,13,-1.3,0,24,26.4)+box(-13,13,-1.8,0,8,11),wall()+band(24,1.7,1.4)+yz([(.2,0),(-3,0),(-3,8),(0,13),(.2,13)],-13,13))
W0=rarch(4.4,24,10)
S['Window and sill']=(wall()-xz(W0,-1,9)+xz(rarch(4.4,24,24,g=1.6)-rarch(4.4,24,20),-1.3,0)+box(-7,7,-2.2,0,8,10),
  wall()-M.batch_hull([xz(parch(5.4,24,10),-.1,0),xz(parch(4.1,24,12),2.4,2.5)])-xz(parch(4.1,24,12),0,9)+(xz(parch(5.4,24,24,g=1.5)-parch(5.4,24,20),-1.,.1)-yz([(-3,20),(0,20),(0,24),(-1.2,25.4),(-3,25.4)],-13,13))+add([yz([(0,21),(-1,23),(-1,24.6),(0,25)],x-1.2,x+1.2) for x in(-6.4,6.4)])+yz([(.2,4.8),(0,4.8),(-2.4,8.4),(-2.4,9.8),(2.4,12),(2.4,9)],-7,7))
bx_=np.linspace(-10.6,10.6,4)
S['Balcony']=(wall()+box(-13,13,-9,0,22,24)+rails(24,-8),wall()+table(20.4,8.4,3,3.3,bx_,2.9,2.2)+box(-13,13,-9,0,23.6,24.8)+yz([(0,23.0),(-8.4,23.0),(-9,23.8),(0,23.8)],-13,13)+rails(24.8,-8.1))
S['Battlements']=(wall()+box(-13,13,-3,5,32,36)+mer(36,-3,-.6),wall()+table(30.2,3.2,2,2.4,np.linspace(-11.6,11.6,6),2.,1.)+box(-13,13,-3.2,5,32,36)+add([yz([(-3.2,36),(-.8,36),(-.8,40),(-3.2,40.9)],x-2.3,x+2.3) for x in(-10.7,-3.57,3.57,10.7)]))
def tur(new):
    R=5.2; c=wall()
    if not new: t=cyl(R,22,38,n=64)+cyl(.6,17,22,R,n=64)+cyl(R+1.3,33,36,n=64)+add([box(R-1,R+1.3,-1.4,1.4,36,38.6).rotate([0,0,60*i]) for i in range(6)])
    else:
        pr=[(0,7)]; z=7.; r=.5; n=5
        for i in range(n): r1=.5+(R+.5-.5)*(i+1)/n; pr+=[(r,z),(r1-.15,z+(r1-r)*1.15),(r1,z+(r1-r)*1.15+.35),(r1,z+(r1-r)*1.15+1.1)]; z+=(r1-r)*1.15+1.1; r=r1-.35
        t=M.revolve(CS([pr+[(R,z),(R,31.4),(R+1.5,33.4),(R+1.5,36),(0,36)]]),64)+add([box(R-1,R+1.5,-1.5,1.5,36,38.8).rotate([0,0,60*i]) for i in range(6)])
    return c+t.translate([0,-1.5,0])
S['Turret']=(tur(0),tur(1))
S['Pier']=(wall()+box(-3,3,-3.,0,0,30)+box(-4.4,4.4,-4.4,0,30,32)+box(-13,13,-4.4,0,32,35),
  wall()+yz([(.2,0),(-7,0),(-6.4,6),(-4.6,9),(-4.2,17),(-2.8,20),(-2.6,26),(.2,26)],-3.6,3.6)+add([M.batch_hull([box(-3.6,3.6,-2.6,.2,25.9,26),box(-3.6-4.*k,3.6+4.*k,-2.6-1.8*k,.2,26+4.*k,26.1+4.*k)]) for k in(1.,)])+(yz([(.2,26.5),(0,26.5),(-4.4,31),(-4.4,35),(.2,35)],-13,13)))
def check(m,lim=70.,H=.2):
    off=H*np.tan(np.radians(lim)); top=m.bounding_box()[5]; p=None; a=0; w=0
    for z in np.arange(H/2,top,H):
        c=m.slice(float(z))
        if p is not None:
            A=(c-p.offset(off,mf.JoinType.Round,2.,12)).offset(-.05,mf.JoinType.Miter,2.,4)
            if not A.is_empty(): a+=A.area()
        p=c
    return a
out=[]
for n,(a,b) in S.items():
    r=[check(a),check(b)]; print('%-16s now %.0f mm2 in the air, mason version %.0f'%(n,*r),[len(x.decompose()) for x in(a,b)]); q=[]
    for i,m in enumerate((a,b)):
        k=m.to_mesh(); v=np.asarray(k.vert_properties)[:,:3]; f=np.asarray(k.tri_verts); trimesh.Trimesh(v,f).export(f'../out/mas_{len(out)}_{i}.stl'); q.append(dict(v=v.round(3).ravel().tolist(),f=f.ravel().tolist()))
    out.append(dict(n=n,r=r,m=q))
json.dump(out,open('../out/masonry.json','w'))
