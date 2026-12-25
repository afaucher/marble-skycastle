# Mason's shapes that print without support (70 degrees from upright at most). Used by castle4.py.
from style import *
RP=1.64                                         # arc radius / half width: 67 degrees at the crown, just pointed
SPR=np.sqrt(RP**2-(RP-1)**2)-1                  # how much taller than a round arch of the same width (x half width)
def parch(a,zs,zb,x=0,g=0.,n=20):
    R=RP*a+g; c=(RP-1)*a; k=max(5,n//2+1); t=np.linspace(0,np.arccos(c/R),k); p=[(R*np.cos(q)-c,zs+R*np.sin(q)) for q in t]; p[-1]=(0.,p[-1][1])
    return CS([([(x+a+g,zb)] if zb<zs-1e-6 else [])+[(x+u,v) for u,v in p]+[(x-u,v) for u,v in p[-2::-1]]+([(x-a-g,zb)] if zb<zs-1e-6 else [])])
def spring(a,zs,up=0.): return zs-SPR*a*(1-up)  # springing height; up=0 keeps the crown of the old round arch, up=1 keeps its springing
def rarch(a,zs,zb,x=0,g=0.,n=20,up=0.): z=spring(a,zs,up); return parch(a,z,min(zb,z),x,g,n)
def rband(x0,x1,y0,y1,z0,z1,p,k=.75):          # band or cap round a block: outline given is the outside, p = how far it stands out
    return M.batch_hull([box(x0,x1,y0,y1,z0,z1),box(x0+p,x1-p,y0+p,y1-p,z0-k*p,z1)])
def sill(x0,x1,yf,p,z0,z1,s=1): m=M.batch_hull([box(x0,x1,-p,.2,z0,z1),box(x0,x1,-.01,.2,z0-.75*p,z1)]); return (m if s>0 else m.mirror((0,1,0))).translate([0,yf,0])     # ledge on a wall face at y=yf looking to -y (s=1) or +y
def cring(r,R,z0,z1,n=96): return cyl(r,z0-.75*(R-r),z0+.01,R,n=n)+cyl(R,z0,z1,n=n)
def corbel(x,z,p,n,w,h):                       # n courses of splayed stones, top at z, wall face y=0, looking to -y
    o=[]
    for i in range(n):
        a,b=p*i/n,p*(i+1)/n; z0=z-h*(n-i); k=.35*h; W=w/2+.12*i; o.append(M.batch_hull([box(x-W,x+W,-a-.01,1,z0-.01,z0+h),box(x-W,x+W,-b,1,z0+h-k,z0+h)]))
    return add(o)
def ctable(xs,z,p,z1,w=2.2,n=2,h=2.):          # corbel table: corbels at xs joined by little pointed arches, band up to z1
    m=box(xs[0]-w/2,xs[-1]+w/2,-p,1,z,z1)-add([xz(parch((b-a-w)/2-.12*(n-1),z-.02,z-1,x=(a+b)/2,n=12),-p-1,0) for a,b in zip(xs,xs[1:])]); return m+add([corbel(x,z,p,n,w,h) for x in xs])
def coned(R,z,n=5):                             # stone rings growing out of a wall, carrying a turret whose underside is at z
    r=.5; pr=[]; H=0.
    st=(R-.5)/n
    for i in range(n): r1=r+st; pr+=[(r-(.25 if i else 0),H),(r1,H+st*.95+.2),(r1,H+st*.95+.9)]; H+=st*.95+.9; r=r1
    return M.revolve(CS([[(0,0)]+pr+[(0,H)]]),64).translate([0,0,z-H])
def mturret(R,z0,z1,n=5): return turret(R,z0,z1,0,corbel=0,c=(99,99))[0]+coned(R,z0+.01,n)
