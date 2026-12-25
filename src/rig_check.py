from entry_rig import *
import trimesh
P_=parts() ; sc=trimesh.Scene(); 
pos=dict(body=(100,130,0),screw=(170,110,0),shaft=(155,40,0),washer=(200,150,0),crank=(200,110,0),cap=(0,0,0),spacer=(0,0,0))
for k,m in P_.items():
    t=tm(PRINT[k](m)); n=t.face_normals; c=t.triangles_center
    bad=(n[:,2]<-np.cos(np.radians(44)))&(c[:,2]>.05)            # flatter than 45 deg, not on the bed
    adj=t.face_adjacency; g=trimesh.graph.connected_components(adj[bad[adj].all(1)],nodes=np.where(bad)[0])
    print(k,'steep-down area %.0f mm2'%t.area_faces[bad].sum())
    for f in sorted(g,key=lambda f:-t.area_faces[f].sum())[:7]:
        v=t.vertices[t.faces[f]].reshape(-1,3); a=t.area_faces[f].sum()
        if a>3: print('    %.1f mm2'%a,v.min(0).round(1),v.max(0).round(1))
    # wall thickness by rays going inward
    q,fi=trimesh.sample.sample_surface(t,4000,seed=1); d=-t.face_normals[fi]; o=q+d*1e-3
    l,ir,_=t.ray.intersects_location(o,d,multiple_hits=False); th=np.linalg.norm(l-o[ir],axis=1); print('    thickness 1st pct %.2f, under .8: %.2f%%'%(np.percentile(th,1),(th<.8).mean()*100), 'at',q[ir[th<.8]][:3].round(1).tolist())
