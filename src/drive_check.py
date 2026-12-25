import drive_rig as D; from drive_rig import *; import sys
from envelope import load; G=load()
def cad(i):
    g=G[i]; v=(g['v']@g['R'][0].T+g['t'][0]).astype('f4'); f=np.array(g['o']['i'] or np.arange(len(v))).reshape(-1,3); return trimesh.Trimesh(v,f,process=True).apply_translation([D.F-67,0,0])
if 'shaft' in sys.argv:
    s=trimesh.intersections.mesh_plane(cad(125),[1,0,0],[D.F-6,0,0]).reshape(-1,3)[:,1:]-[21.6,-18]
    h=[np.ptp(s@[np.cos(a),np.sin(a)]) for a in np.radians(np.arange(0,180,.25))]; print('flats %.2f at %.1f deg, round %.2f'%(min(h),np.argmin(h)*.25,max(h))); sys.exit()
f=frame(); main,st,wd,mp=placed(); ALL={**main,**st,**wd,**mp}
br=lambda a:a-0; ring=cyl(11.995,0,7,n=96)-cyl(4.485,-1,8,n=96); BR=dict(brgA=AX(ring).translate([XA-3.5,0,ZA]),brgB=AX(ring).translate([XB-3.5,0,ZA]),brgC=ring.translate([0,0,-1.96]))
W=dict(wA=wedge().rotate([90,0,90]).translate([XA-3,-23,ZR+.02]),wB=wedge().rotate([90,0,90]).translate([XB-3,-23,ZR+.02]),wG=gwedge().rotate([90,0,0]).translate([F-2.2,11.,ZR+1.02]))
groups=dict(main=main,stub=st,wheel=wd,motor=mp); print('-- static overlaps mm3 (gears of other shafts are checked in the turning test)')
own={n:k for k,g in groups.items() for n in g}
N=list(ALL); bad=0
for n,m in ALL.items():
    v=(m^f).volume(); vb=sum((m^b).volume() for b in BR.values()); 
    if v>.01 or vb>.01: print('   ',n,'frame %.2f bearings %.2f'%(v,vb)); bad+=1
for i,a in enumerate(N):
    for b in N[:i]:
        if own[a]==own[b]:
            v=(ALL[a]^ALL[b]).volume()
            if v>.01: print('   ',a,b,'%.3f'%v); bad+=1
for n,b in BR.items(): print('   ',n,'to frame overlap %.3f'%(b^f).volume())
print('   wedge overlaps frame / bearing: ',[round((w^f).volume(),2) for w in W.values()],[round((w^b).volume(),3) for w,b in zip(W.values(),BR.values())])
for d in(0,2,5): print('   wedges pulled back',d,'mm: overlap with bearing',[round((W[k].translate([0,d,0])^BR[b]).volume(),3) for k,b in(('wA','brgA'),('wB','brgB'))])
print('   wedge to bearing gap: %.2f %.2f'%tuple(W[a].min_gap(BR[b],3.) for a,b in(('wA','brgA'),('wB','brgB'))))
print('-- whole turn, each group against the frame and the other groups: smallest gap')
def turn(g,a): 
    R=dict(main=lambda m:m.translate([0,0,18]).rotate([a,0,0]).translate([0,0,-18]),stub=lambda m:m.rotate([0,0,a]),wheel=lambda m:m.translate([-XW,0,3]).rotate([0,a,0]).translate([XW,0,-3]),motor=lambda m:m.translate([0,-YM,18]).rotate([a,0,0]).translate([0,YM,-18]))[g]; return R
def env(m,ax,p):      # everything a part sweeps in a full turn round an axis: exact outer envelope, as a solid of revolution
    t=tm(m); v=t.vertices-p; k='xyz'.index(ax); h=v[:,k]; r=np.linalg.norm(np.delete(v,k,1),axis=1); e=t.edges_unique; q=np.unique(np.round(np.c_[h[e[:,0]],r[e[:,0]],h[e[:,1]],r[e[:,1]]],2),axis=0); q[q[:,0]>q[:,2]]=q[q[:,0]>q[:,2]][:,[2,3,0,1]]; q=np.unique(q[q[:,2]-q[:,0]>.004],axis=0)
    c=CS.batch_boolean([CS([[(0,a),(b,a),(d,c_),(0,c_)]]) for a,b,c_,d in q],OpType.Add); m=M.revolve(c,120)
    return (AX(m) if ax=='x' else m.rotate([-90,0,0]) if ax=='y' else m).translate([float(x) for x in p])
AXS=dict(main=('x',(0,0,ZA)),stub=('z',(0,0,0)),wheel=('y',(XW,0,-3.)),motor=('x',(0,YM,ZA)))
EN={n:env(m,*AXS[own[n]]) for n,m in ALL.items()}; sw={k:add([EN[n] for n in g]) for k,g in groups.items()}; fw=f+add(list(W.values())); S={k:add(list(g.values())) for k,g in groups.items()}
for n,m in EN.items():
    v=(m^fw).volume(); print('   ',n,'to frame+wedges:','HIT %.2f mm3'%v if v>.01 else 'gap %.2f'%m.min_gap(fw,8.))
for a,b in(('stub','wheel'),('stub','motor'),('wheel','motor')): print('   ',a,b,'overlap %.2f'%(sw[a]^sw[b]).volume(),'gap %.2f'%sw[a].min_gap(sw[b],6.))
for a,b,n in(('stub','main','crown_pinion'),('wheel','main','worm'),('motor','main','g_motor')):
    o=add([EN[k] for k in main if k!=n]); v=(o^sw[a]).volume(); print('   ',a,'to the rest of the main shaft:','HIT %.2f'%v if v>.01 else 'gap %.2f'%sw[a].min_gap(o,6.))
print('-- gearbox (CAD, check only)'); from trimesh.collision import CollisionManager as CMg
box_=[cad(i) for i in(129,130,131)]; mot=[cad(i) for i in(125,)]
def cm(ms): 
    c=CMg(); [c.add_object(str(i),t) for i,t in enumerate(ms)]; return c
C=cm(box_)
for n,m in(('frame',f),('gearbox wedge',W['wG']),('main shaft swept',sw['main']),('pinion swept',sw['motor']),('stub swept',sw['stub'])): t=tm(m); h=C.in_collision_single(t); print('   ',n,'touches' if h else 'gap %.2f'%C.min_distance_single(t))
for d in((0,.12,0),(0,-.12,0),(0,.3,0),(0,-.3,0),(.12,0,0),(-.12,0,0),(.3,0,0),(-.3,0,0),(0,0,.04),(0,0,.2)): t=tm(f.translate([-x for x in d])); print('    gearbox moved',d,'touches' if C.in_collision_single(t) else 'free')
t0=tm(f); print('    lifted out downwards 1..12 mm:',['hit' if C.in_collision_single(t0.copy().apply_translation([0,0,z])) else 'ok' for z in(1,3,6,12)],'| with pinion against main shaft:',['hit' if cm([tm(ALL['motor_pinion'])]).in_collision_single(tm(S['main']).apply_translation([0,0,z])) else 'ok' for z in(12,)])
print('    gearbox lowest z',min(b.bounds[0][2] for b in box_).round(2),'highest',max(b.bounds[1][2] for b in box_).round(2))
print('-- overhangs, print orientation (mm2 of faces flatter than 30 deg, above the bed)')
def oh(m,n):
    t=tm(m); nn=t.face_normals; c=t.triangles_center; k=(nn[:,2]<-.87)&(c[:,2]>.3); a=t.area_faces[k]; print('   ',n,'%.0f'%a.sum(),end=' ')
    if a.sum()>3:
        s=t.submesh([np.where(k)[0]],append=True); print([(np.round(q.bounds,1).tolist()) for q in s.split(only_watertight=False) if q.area>3][:12],end='')
    print()
oh(f.rotate([180,0,0]).translate([0,0,TOP]),'frame'); oh(add(plate()),'parts')
