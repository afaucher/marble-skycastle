# Layer-by-layer print check of one of the three castle parts, standing upright. usage: printcheck.py back|middle|front
# A spot is "in the air" when it lies further out than a 70 degree slope from the layer below; it is then either an island, a bridge/ledge.
import json,base64,sys,time
from style import *
t0=time.time(); W=sys.argv[1]; LIM=float(sys.argv[2]) if len(sys.argv)>2 else 70.; H=.4; off=H*np.tan(np.radians(LIM))
import split; m=split.cut(add(list(split.load().values())),W); cr_=[x for x in m.decompose() if x.volume()<30]; print('crumbs left out',[round(x.volume(),1) for x in cr_]); m=add([x for x in m.decompose() if x.volume()>=30])
ps=sorted(m.decompose(),key=lambda q:-q.volume()); bb=m.bounding_box()
print(W,'size',[round(bb[i+3]-bb[i],1) for i in range(3)],'pieces',[(round(q.volume()),[int(a) for a in q.bounding_box()]) for q in ps if q.volume()>1][:14])
trimesh_=m.to_mesh(); import trimesh; trimesh.Trimesh(np.asarray(trimesh_.vert_properties)[:,:3],np.asarray(trimesh_.tri_verts)).export(f'../out/part_{W}.stl')
isl=[]; air=[]; prev=None; tot=0
for z in np.arange(H/2,bb[5],H):
    c=m.slice(float(z))
    if prev is not None:
        a=(c-prev.offset(off,__import__('manifold3d').JoinType.Round,2.,12)).offset(-.1,__import__('manifold3d').JoinType.Miter,2.,4) if not c.is_empty() else c
        if not a.is_empty():
            for q in a.decompose():
                A=q.area()
                if A<.6: continue
                b=q.bounds(); r=0.
                # reach: how far it can be shrunk before it vanishes = half the bridge span / ledge depth
                lo,hi=0,20.
                for _ in range(7):
                    r=(lo+hi)/2
                    if q.offset(-r,__import__('manifold3d').JoinType.Miter,2.,4).is_empty(): hi=r
                    else: lo=r
                new=(q.offset(.15,__import__('manifold3d').JoinType.Miter,2.,4)^prev.offset(off,__import__('manifold3d').JoinType.Round,2.,12)).is_empty()
                (isl if new else air).append((round(A,1),round(2*lo+.2,1),[round((b[0]+b[2])/2),round((b[1]+b[3])/2),round(float(z),1)],[round(b[2]-b[0],1),round(b[3]-b[1],1)])); tot+=A
    prev=c
# islands = something starting in mid-air
print(' starts in mid-air',len(isl)); [print('   ',q) for q in sorted(isl,key=lambda q:-q[0])[:30]]
print(' over the limit but attached',len(air),'area %.0f mm2'%sum(q[0] for q in air),' wider than 3 mm:',sum(q[1]>3 for q in air)); [print('   ',q) for q in sorted(air,key=lambda q:-q[1]*q[0]**.5)[:30]]
json.dump(dict(isl=isl,air=air),open(f'../out/pc_{W}.json','w')); print(' %.0fs'%(time.time()-t0))
