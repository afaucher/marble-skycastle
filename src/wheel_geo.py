"""Printed solids of the wheel rig as the ball simulation's collision geometry. Wheel 1 is cranked, wheel 2 is loose and driven only by gear teeth."""
from wheel_rig import *; from gears import profile
D=build(); W=float(sys.argv[2]) if len(sys.argv)>2 else .396; mode=sys.argv[3] if len(sys.argv)>3 else 'gear'; ph=float(sys.argv[4]) if len(sys.argv)>4 else 0.
out=open('../sim/'+sys.argv[1],'wb')
def put(ty,par,m): T=tm(m).triangles; par=(list(map(float,par))+[0]*16)[:16]; out.write(struct.pack('<ii16d',ty,len(T),*par)); out.write(np.asarray(T).astype('<f8').tobytes())
put(0,[],add([D[k] for k in('frame','cover','f1','f2')])); put(1,[UX,0,C1,0,-W,0],D['w1']+D['s1']+D['crank'])
t=tm(add([D[k] for k in('w2','g2','s2','collar')])); t.density=1.24e-3; I=t.mass_properties['inertia'][1,1]; print('wheel 2 with gear: %.1f g, inertia %.0f'%(t.mass,I))
if mode=='gear': put(4,[UX,0,C2,0,1,0,1,I,float(ph or 2000.),30.,0.],D['w2']+D['s2'])
else: put(1,[UX,0,C2,0,W,0],turn(D['w2'],C2,ph)+D['s2'])
out.close()
from shapely.geometry import LineString
g=open('../sim/gear60.bin','wb')
for a in(3.,0.):      # wheel 1 starts with a tooth up, wheel 2 with a gap down
    q=profile(60,1.,B).rotate(a); P=np.array(max(q.to_polygons(),key=len)); an=np.degrees(np.arctan2(P[:,1],P[:,0])); k=np.argsort(an); P=P if ((P[:,0]*np.roll(P[:,1],-1)-P[:,1]*np.roll(P[:,0],-1)).sum()>0) else P[::-1]
    an=np.degrees(np.unwrap(np.arctan2(P[:,1],P[:,0]))); i=np.where((an>an[0]+174-an[0]%6)&(an<an[0]+192-an[0]%6))[0]; L=LineString(P[i]); L=np.array(L.simplify(.003).segmentize(.3).coords); an=np.degrees(np.arctan2(L[:,1],L[:,0])); b0=np.round(np.degrees(np.unwrap(np.arctan2(L[:,1],L[:,0]))).mean()/6)*6; c,s=np.cos(np.radians(-b0)),np.sin(np.radians(-b0)); L=np.c_[L[:,0]*c-L[:,1]*s,L[:,0]*s+L[:,1]*c]; an=np.degrees(np.arctan2(L[:,1],L[:,0])); L=L[(an>-3.6)&(an<3.6)]; print('one tooth:',len(L),'points, r %.2f..%.2f'%(np.hypot(*L.T).min(),np.hypot(*L.T).max())); g.write(struct.pack('<i',len(L))+L.astype('<f8').tobytes())
g.close()
