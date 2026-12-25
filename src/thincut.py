"""Upright pieces left too thin by the two cuts: in each part, slices of stone touching a cut plane that are thinner than LIM and taller than a few mm."""
import sys; from style import *; import split
W=sys.argv[1]; LIM=float(sys.argv[2]) if len(sys.argv)>2 else 1.6; A=add(list(split.load().values())); m=split.cut(A,W); H=2.; Y=dict(back=[0.],middle=[0.,-57.],front=[-57.],frame=[])[W]; hit={}
for z in np.arange(1.,m.bounding_box()[5],H):
    c=m.slice(float(z)); 
    if c.is_empty(): continue
    thin=c-c.offset(-LIM/2,__import__('manifold3d').JoinType.Miter,2.).offset(LIM/2+.02,__import__('manifold3d').JoinType.Miter,2.)
    for q in thin.decompose():
        b=q.bounds()
        if q.area()<.8 or b[2]-b[0]<1.2: continue
        for y in Y:
            if min(abs(b[1]-y),abs(b[3]-y))<.06: hit.setdefault((round((b[0]+b[2])/2/4)*4,y),[]).append((float(z),b[2]-b[0],b[3]-b[1]))
RUN={}
for k,v in sorted(hit.items()):
    r=[v[0]]
    for a in v[1:]+[(1e9,0,0)]:
        if a[0]-r[-1][0]<=H+.1: r.append(a)
        else:
            if r[-1][0]-r[0][0]>=6: print(W,'cut y=%g'%k[1],'x~%d'%k[0],'z %.0f-%.0f'%(r[0][0],r[-1][0]),'width %.1f thin %.1f'%(np.median([a_[1] for a_ in r]),np.median([a_[2] for a_ in r])))
            r=[a]
