import cadquery as cq, numpy as np, pickle
from shapely.geometry import Polygon
D='/home/user/marble/cad_dl/x/CyberBrick Module CAD Models/030 Micro DC Motor with SH1.0-LA024/'
o=cq.importers.importStep(D+'030 Micro DC Motor with SH1.0 - Reducer-LA024.stp').solids().vals()
def sec(s,y):
    f=cq.Workplane('XZ',origin=(0,y,0)).add(s).section() if 0 else s.intersect(cq.Workplane('XZ',origin=(0,y+.01,0)).rect(200,200).extrude(.02).val())
    return f
import trimesh
def tm(s,t=.03):
    v,f=s.tessellate(t,.2); return trimesh.Trimesh(np.array([p.toTuple() for p in v]),f,process=True)
for i in (0,1,2,3,4):
    m=tm(o[i]); b=m.bounds; c=(b[0]+b[1])/2
    for y in np.linspace(b[0][1]+.4,b[1][1]-.4,7):
        s=m.section(plane_origin=[0,y,0],plane_normal=[0,1,0])
        if s is None: continue
        P=[l[:,[0,2]] for l in s.discrete]; P.sort(key=lambda q:-np.abs(Polygon(q).area)); q=P[0]-c[[0,2]]
        a=np.linspace(-np.pi,np.pi,1440,endpoint=False); th=np.arctan2(q[:,1],q[:,0]); r=np.hypot(*q.T); k=np.argsort(th); R=np.interp(a,th[k],r[k],period=2*np.pi); F=np.abs(np.fft.rfft(R-R.mean())); n=np.argmax(F[3:60])+3
        print('body',i,'y %.1f'%y,'centre xz',c[[0,2]].round(2),'rmin %.2f rmax %.2f teeth~%d (%.2f)'%(R.min(),R.max(),n,F[n]/720),'loops',len(P))
for i in (10,11): 
    b=o[i].BoundingBox(); print('housing',i,[round(v,2) for v in (b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)])
    for q in o[i].Faces():
        if q.geomType()=='CYLINDER':
            c=q._geomAdaptor().Cylinder(); d=c.Axis().Direction(); l=c.Axis().Location()
            if abs(d.Y())>.9 and c.Radius()<2.6: print('  hole r %.2f at x %.2f z %.2f len %.1f'%(c.Radius(),l.X(),l.Z(),q.BoundingBox().ylen))
m=cq.importers.importStep(D+'030 Micro DC Motor with SH1.0-LA024 .stp').solids().vals()[0]
for q in m.Faces():
    if q.geomType()=='CYLINDER':
        c=q._geomAdaptor().Cylinder(); b=q.BoundingBox()
        if c.Radius()<7.8 and b.ylen>.3: print('motor cyl r %.3f y %.2f..%.2f'%(c.Radius(),b.ymin,b.ymax),'at',round(c.Axis().Location().X(),2),round(c.Axis().Location().Z(),2))
