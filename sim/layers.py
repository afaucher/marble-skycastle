import sys; sys.path.insert(0,'../src')
from style import *; import manifold3d as mf
def layers(m,h=.2,z0=None,eps=.004,grow=0.):
    """only the outside faces of the part cut into flat layers: side walls plus the exposed treads"""
    b=m.bounding_box(); z0=b[2] if z0 is None else z0; n=int(np.ceil((b[5]-z0)/h-1e-6)); C=[m.slice(float(z0+(i+.5)*h)).simplify(eps) for i in range(n)]; C=[c.offset(grow) if grow else c for c in C]; o=[]
    def flat(c,z,up):
        if c.is_empty() or c.area()<1e-4: return
        p=c.to_polygons(); v=np.concatenate(p); t=np.asarray(mf.triangulate(p)); q=np.c_[v,np.full(len(v),z)][t]; o.append(q if up else q[:,::-1])
    for i,c in enumerate(C):
        a,d=z0+i*h,z0+(i+1)*h
        for p in c.to_polygons():
            p=np.asarray(p); r=np.roll(p,-1,0); A=np.c_[p,np.full(len(p),a)]; B=np.c_[r,np.full(len(p),a)]; Q=A+[0,0,h]; R_=B+[0,0,h]; o.append(np.stack([A,B,R_],1)); o.append(np.stack([A,R_,Q],1))
        flat(c-C[i+1] if i+1<n else c,d,1); flat(c-C[i-1] if i else c,a,0)
    return np.concatenate(o)
