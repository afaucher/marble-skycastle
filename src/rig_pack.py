from entry_rig import *
import trimesh, zipfile, json
P_=parts(); pos=dict(body=(70,110,0),shaft=(114,40,0),screw=(142,60,0),washer=(138,88,0),spacer=(158,88,0),crank=(190,100,0),cap=(150,130,0)); sc=trimesh.Scene(); V={}
allm=[]
for k,m in P_.items():
    t=tm(PRINT[k](m)); t.apply_translation(pos[k]); sc.add_geometry(t,node_name=k,geom_name=k); allm.append(t)
sh=trimesh.load(O+'shims.stl'); sh.apply_translation((110,180,0)); allm.append(sh)
for i,q in enumerate(sh.split()): q.apply_translation((0,0,0)); sc.add_geometry(q,node_name=f'shim_{"2mm" if q.extents[2]>1.5 else "1mm"}',geom_name=f'shim{i}')
b=sc.bounds; print('plate',b.round(1).tolist())
from trimesh.collision import CollisionManager
C=CollisionManager(); [C.add_object(str(i),t) for i,t in enumerate(allm)]; print('plate min gap %.1f'%C.min_distance_internal())
sc.export(O+'screw_entry_test.3mf')
r=trimesh.load(O+'screw_entry_test.3mf'); print('3mf',len(r.geometry),[g.is_watertight for g in r.geometry.values()],r.extents.round(1))
with zipfile.ZipFile(O+'screw_entry_test_stl.zip','w',zipfile.ZIP_DEFLATED) as z: [z.write(O+f'{k}.stl',f'{k}.stl') for k in [*P_,'shims','ball_half']]
bs=trimesh.Scene(); hb=trimesh.load(O+'ball_half.stl')
for i in range(20): q=hb.copy(); q.apply_translation((100+13*(i%5),100+13*(i//5),0)); bs.add_geometry(q,node_name=f'half{i+1}',geom_name=f'half{i+1}')
bs.export(O+'printed_balls_x10.3mf'); print('balls',len(trimesh.load(O+'printed_balls_x10.3mf').geometry))
big=box(0,100,-200,100,-10,200); D=[]
f=lambda m,c,x=0:D.append((tm(m).triangles.reshape(-1).round(3).tolist(),c,x))
B=[(0,-13,ZF),(0,-13,ZF+20),(0,-40,feed(-40)+4),(0,-48.2,feed(-48.2)+4),(0,-22,feed(-22)+4),(0,-50,exitz(-50)+4)]
br=brgs()
for view in (0,1):
    X=0 if not view else 0
    for k,m in P_.items(): f(m-big if view and k in('body','cap') else m,{'body':'#d9d4c8','cap':'#b9c4b0','screw':'#e8781e','crank':'#e8781e'}.get(k,'#6b7885'),view)
    for q in br: f(q-big if view else q,'#9aa7b5',view)
    for q in B: f(M.sphere(4,40).translate(q),'#c9d2da',view)
open(O+'v.json','w').write(json.dumps(D))
