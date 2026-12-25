"""General thinness check on one separate print: anything thinner than LIM (not only at the cuts) that runs up more than 8 mm."""
import sys; from style import *; import split, manifold3d as mf; J=mf.JoinType.Miter
W,LIM=sys.argv[1],float(sys.argv[2]); m=split.cut(add(list(split.load().values())),W); H=2.; hit={}
for z in np.arange(1.,m.bounding_box()[5],H):
    for c in m.slice(float(z)).decompose():
        if c.offset(-LIM/2,J,2.).is_empty() and c.area()>.3: b=c.bounds(); hit.setdefault((round((b[0]+b[2])/6)*3,round((b[1]+b[3])/6)*3),[]).append((float(z),min(b[2]-b[0],b[3]-b[1]),c.area()))
for k,v in sorted(hit.items()):
    r=[v[0]]
    for a in v[1:]+[(1e9,0,0)]:
        if a[0]-r[-1][0]<=H+.1: r.append(a)
        else:
            if r[-1][0]-r[0][0]>=8: print(W,'free-standing thin piece at',k,'z %.0f-%.0f'%(r[0][0],r[-1][0]),'section %.1f mm2, narrowest %.1f'%(np.median([q[2] for q in r]),min(q[1] for q in r)))
            r=[a]
