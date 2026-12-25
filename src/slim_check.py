"""Compares the slim tipping arm stand and fits plate with the first versions (/tmp/old): working surfaces must be the same."""
from tip_rig import *
def L(p): t=trimesh.load(p); return t,M(Mesh(np.asarray(t.vertices,'f4'),np.asarray(t.faces,'u4')))
to,o=L('/tmp/old/tip_stand.stl'); tn,n=L('../testpiece/tip_stand.stl'); o=o.translate([18,-22,122]); b=body.bounding_box(); n=n.translate([float(v) for v in b[:3]])
sd=lambda R:round(((o-n)^R).volume()+((n-o)^R).volume(),2)
tube=M.batch_hull([M.sphere(4.5,48).translate([*(P0+[0.8,0,.1])]),M.sphere(4.5,48).translate([*P1])])
print('trough round the ball',sd(tube)); print('fork pockets +1 mm',sd(add([M.batch_hull([M.cube([1.2,1.2,1.2],True).translate(p) for p in [(x,y,z) for x in bb[0::3] for y in(19.7,bb[4]) for z in bb[2::3]]]) for bb in[f.bounding_box() for f in FP]])))
sw2=add([pose(i,q).translate(d) for i in(0,1) for q in np.linspace(4,24,6) for d in g_]); print('arm sweep: stone in it, old %.2f new %.2f'%((sw2^o).volume(),(sw2^n).volume()))
fc=xzp([(112.3,157.2),(105.8,163.6),(105.8,192),(104.8,192),(104.8,163),(111.3,157)],-8.4,8.4); print('bounce face',sd(fc)); print('tray floor top z old/new',[round(m.trim_by_plane([0,0,-1],-126).trim_by_plane([1,0,0],55).trim_by_plane([-1,0,0],-65).trim_by_plane([0,1,0],-5).trim_by_plane([0,-1,0],-5).bounding_box()[5],2) for m in(o,n)])
for i in(0,1): print('stop angles old/new',[max(q for q in np.arange(4,28,.25) if (pose(i,q)^m).volume()<.03) for m in(o,n)])
def rep(k,p):
    t,m=L(p); nz=t.face_normals[:,2]; c=t.triangles_center[:,2]; a=t.area_faces; print(k,'cm3 %.1f surface cm2 %.0f closed %s pieces %d size %s | down-faces flatter than 30 deg: %.0f mm2, 30-37: %.0f'%(t.volume/1000,t.area/100,t.is_watertight,len(m.decompose()),t.extents.round(1).tolist(),a[(nz<-.866)&(c>.3)].sum(),a[(nz<-.8)&(nz>=-.866)&(c>.3)].sum()))
    if 'new' in k:
        j=np.where((nz<-.866)&(c>.3))[0]; j=j[np.argsort(-a[j])][:12]; print('   ',[(t.triangles_center[q].round(1).tolist(),round(float(a[q]),1)) for q in j])
for f in('tip_stand','fits'): rep(f+' old','/tmp/old/%s.stl'%f); rep(f+' new','../testpiece/%s.stl'%f)
for n_,q in(('old only',(o-n)^tube),('new only',(n-o)^tube)): print(n_,[(round(x.volume(),2),np.round(x.bounding_box(),2).tolist()) for x in q.decompose() if x.volume()>.02])
