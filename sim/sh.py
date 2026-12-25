from rig import *; import entry_rig_v2 as o
s=e.shaft(); m=e.screw(); B=e.body(); q=o.shaft()
print(s.status().name,len(s.decompose()),'new minus old volume (should be 0) %.4f'%(s-q).volume(),'removed %.0f'%(q-s).volume())
for n,p in(('screw v3',m),('crank',e.crank()),('washer',e.washer()),('body',B),('cap',e.cap_()),('spacer',e.spacer())): print(n,'overlap %.3f gap %.2f'%((s^p).volume(),s.min_gap(p,3)))
print('gap to 8.97 bearing bore %.3f'%((8.97-8.7)/2))
S=e.PRINT['shaft'](s); K=e.PRINT['screw'](m); ts=tm(S); tk=tm(K); print('shaft',ts.extents.round(1),'zmin %.3f'%ts.bounds[0,2],ts.is_watertight,'bed contact %.0f mm2'%S.slice(.02).area(),'at .3: %.0f'%S.slice(.3).area())
ts.export('../testpiece/shaft_v2.stl')
sb=ts.bounds; kb=tk.bounds; tk.apply_translation([(sb[0]+sb[1])[0]/2-(kb[0]+kb[1])[0]/2,sb[1,1]+12-kb[0,1],0]); pl=trimesh.util.concatenate([ts,tk]); pl.export('../testpiece/screw_and_shaft.stl'); print('plate',pl.extents.round(1),pl.is_watertight,'pieces',len(pl.split()))
