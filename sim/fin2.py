from fin import *
B=e.body(); m=e.screw(); sh=e.shaft(); T=tm(PRINT['screw'](m)); T.export('../testpiece/screw_v3.stl')
print('watertight',T.is_watertight,'size',T.extents.round(1),'shaft overlap %.3f gap %.2f'%((m^sh).volume(),m.min_gap(sh,2)),'washer %.3f'%(m^e.washer()).volume())
n=T.face_normals; c=T.triangles_center; bad=(n[:,2]<-.75)&(c[:,2]>.3); print('faces flatter than ~49 deg overhang: %.1f mm2'%T.area_faces[bad].sum(),'at z',np.unique(c[bad][:,2].round(0))[:20],'r',np.hypot(*c[bad][:,:2].T).min().round(1) if bad.any() else '',np.hypot(*c[bad][:,:2].T).max().round(1) if bad.any() else '')
bt=tri(B); b=layers(B); q=b; keep=(abs(q[:,:,0]).min(1)<9)&(q[:,:,1].min(1)<-9)&(q[:,:,2].max(1)>26); s=layers(m,.2,m.bounding_box()[2])
write('rg_L.bin',b[keep],s); write('rg_off.bin',bt,tri(m.translate([.15,.25,0]))); write('rg_offb.bin',bt,tri(m.translate([0,-.3,0]))); write('rg_slow.bin',bt,tri(m),-12.); write('rg_fast.bin',bt,tri(m),-40.); write('rg_n.bin',bt,tri(m))
P_=(.35,.02,.3); J=[('L',)+P_+(1,0,0),('L',)+P_+(1,0,1),('L',)+P_+(1,1,0),('L',.45,.03,.3,1,0,0)]+[(g,)+P_+(k,0,0) for g in('off','offb','slow','fast') for k in(1,7)]+[('n',.45,.03,.3,k,0,0) for k in(1,7)]
with Pool(4) as p:
    for r in p.imap(one,J,chunksize=1): print(r[0],'reached top',r[1],'left',r[2],'lost',r[3],r[4][:2],flush=True)
