"""Clearance, turning, fitting and print checks of the wheel rig, then its meshes for the ball simulation."""
import sys; from wheel_rig import *; from gears import profile; from multiprocessing import Pool
D=build(); S=add([D[k] for k in('frame','cover','f1','f2')]); A1=add([D[k] for k in('w1','g1','s1','crank','clip1')]); A2=add([D[k] for k in('w2','g2','s2','collar','clip2')])
def pose(i,a,dx=0,dz=0,dy=0,tilt=(0,0)):
    cz=(C1,C2)[i]; m=turn((A1,A2)[i],cz,a); 
    if any(tilt): m=m.translate([-UX,1,-cz]).rotate([tilt[0],0,tilt[1]]).translate([UX,-1,cz])
    return m.translate([dx,dy,dz])
def job(a):
    k,v=a
    if k=='free': g1,g2,p=pose(0,v),pose(1,-v),0; return k,v,(g1^S).volume(),(g2^S).volume(),(g1^g2).volume(),min(g1.min_gap(S,1.),g2.min_gap(S,1.)),0
    if k=='sag':      # shafts pushed .2 mm to one side of their holes and leaning as far as the holes allow
        q,s=v; r=JR-2.5+.0; dx,dz=r*np.cos(q),r*np.sin(q); m1=[pose(0,s,dx,dz),pose(0,s,0,0,0,(TL*np.cos(q),TL*np.sin(q)))]; m2=[pose(1,-s,dx,dz),pose(1,-s,0,0,0,(TL*np.cos(q),TL*np.sin(q)))]
        return k,v,max((m^S).volume() for m in m1),max((m^S).volume() for m in m2),max((D_^E_).volume() for D_,E_ in((turn(D['w1'],C1,s),turn(D['w2'],C2,-s)),)),0,0
TL=2.15      # most lean seen in sim/wheel_crank.py
if __name__=='__main__':
    print('checked lean of the shafts %.2f deg'%TL)
    J=[('free',float(v)) for v in np.arange(0,40,1.)]+[('sag',(float(q),float(s))) for q in np.arange(8)*np.pi/4 for s in(0,10,20,30)]
    with Pool(2) as P: R=P.map(job,J,chunksize=4)
    f=[r for r in R if r[0]=='free']; print('turning: worst overlap mm3 wheel1/frame %.4f wheel2/frame %.4f pair %.4f | smallest gap %.2f'%(*(max(r[i] for r in f) for i in(2,3,4)),min(r[5] for r in f)))
    f=[r for r in R if r[0]=='sag']; print('pushed/leaning: worst overlap %.4f %.4f'%tuple(max(r[i] for r in f) for i in(2,3)),[ (np.round(r[1],1).tolist(),round(r[2],2),round(r[3],2)) for r in f if max(r[2:4])>1e-3][:8])
    p,q=profile(60,1.,B),profile(60,1.,B)
    for dc in(-.2,0.,.2,.4):      # gears turned together through one tooth, wheel centres closer / further apart
        w=[]
        for s in np.linspace(0,6,13)[:-1]:
            a=p.rotate(3+float(s)); fr=[l for l in np.arange(-1.5,1.51,.05) if (a^q.rotate(float(-s+l)).translate([0,60+dc])).area()<1e-4]; w.append((min(fr),max(fr)) if fr else None)
        print('gears, centres %+.1f:'%dc,'JAM' if None in w else 'free play %.2f..%.2f mm'%(min(b-a_ for a_,b in w)*np.radians(1)*30,max(b-a_ for a_,b in w)*np.radians(1)*30))
    fr,cv=D['frame'],D['cover']; w=lambda m,o,y:max((m.translate([0,float(t),0])^o).volume() for t in np.linspace(0,y,25))
    print('fitting: shafts from behind %.3f | gears %.3f | wheels from the front %.3f | cover %.3f | crank, collar %.3f | feet up %.3f'%(w(D['s1']+D['s2']+D['g1']+D['g2'],fr,40),0,w(D['w1']+D['w2'],fr,-30),w(cv,fr+D['w1']+D['w2']+D['s1']+D['s2'],-30),w(D['crank']+D['collar']+D['clip1']+D['clip2'],cv+fr,-30),max(((D['f1']+D['f2']).translate([0,0,-float(t)])^(fr+cv)).volume() for t in np.linspace(0,12,9))))
    up=dict(frame=[90,0,0],cover=[-90,0,0],w1=[-90,0,0],w2=[-90,0,0],g1=[90,0,0],g2=[90,0,0],s1=None,s2=None,collar=[-90,0,0],crank=[90,0,0],f1=[0,90,0],f2=[0,90,0]); PR={}
    up['frame']=[-90,0,0]; up['cover']=[90,0,0]; up['w1']=up['w2']=[90,0,0]; up['crank']=up['collar']=up['clip1']=up['clip2']=[-90,0,0]
    for n,r in up.items():
        m=D[n] if r is not None else D[n].rotate([0,90,0]); m=flat(m.rotate(r) if r else m); PR[n]=m; t=tm(m); nz=t.face_normals[:,2]; c=t.triangles_center[:,2]; k=(nz<-.75)&(c>.05); a=t.area_faces[k]; o=np.argsort(-a)[:4]
        base=t.area_faces[(nz<-.99)&(c<.05)].sum(); print('%-7s %s closed %s on bed %.0f mm2, undersides flatter than 41 deg: %.1f mm2'%(n,t.extents.round(1).tolist(),t.is_watertight,base,a.sum()),[(t.triangles_center[k][j].round(1).tolist(),round(a[j],1)) for j in o])
    import pickle; pickle.dump({n:(np.array(m.to_mesh().vert_properties[:,:3]),np.array(m.to_mesh().tri_verts)) for n,m in PR.items()},open('/tmp/wheel_pr.pkl','wb'))
