"""Clearance of a 609 bearing (24 OD x 7) at candidate seats, against drawn solids, CAD boxes and tracks."""
from arch import *
solids()
def ring(c,ax,r=12.,h=3.5):
    ax=np.array(ax,float)/np.linalg.norm(ax); u=np.cross(ax,[0,0,1.] if abs(ax[2])<.9 else [1.,0,0]); u/=np.linalg.norm(u); w=np.cross(ax,u)
    t=np.linspace(0,2*np.pi,48,endpoint=False); return np.array([np.array(c)+q*ax+rr*(np.cos(a)*u+np.sin(a)*w) for q in np.linspace(-h,h,5) for rr in (7,9.5,r) for a in t])
Z=np.load('../out/tracks2.npz'); T={k:Z[k] for k in Z.files if Z[k].ndim==2 and Z[k].shape[1]==3}
def chk(n,c,ax):
    g=ring(c,ax); L=[]
    for s in S:
        d=sdf(s,g).min()
        if d<1: L.append((round(float(d),1),s['t'],s.get('role'),s.get('name') or s.get('spin') or '',np.round(s.get('c',s.get('a')),0).tolist()))
    for q,lo,hi in CADBOX:
        d=np.linalg.norm(np.maximum(np.maximum(np.array(lo)-g,g-np.array(hi)),0),axis=1).min()
        if d<1: L.append((round(float(d),1),'CAD',q))
    for k,t in T.items():
        d=min(np.linalg.norm(t-p,axis=1).min() for p in g[::3])-6.4
        if d<1: L.append((round(float(d),1),'track',k))
    print(n,np.round(c,1),'z %.1f..%.1f'%(g[:,2].min(),g[:,2].max()),'| base floor',BZ,'|',sorted(L,key=str)[:8] or 'CLEAR')
for x in range(-116,112,12): chk('line',(x,0,LZ),(1,0,0))
for z in (-33.5,-30,-12,-7,2,8): chk('screw',(0,0,z),(0,0,1))
print([k for k in dir() if k.startswith('q')][:9]); print([(o['t'],o.get('spin'),np.round(o['a'],1).tolist(),np.round(o['b'],1).tolist()) for o in S if o.get('spin') in('cam','line') and 'b' in o])
