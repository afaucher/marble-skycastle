"""Two plates for the wheel rig, from the print-orientation parts wheel_check.py leaves, plus the assembly picture's meshes."""
import pickle; from wheel_rig import *; from scipy.spatial import cKDTree
P={n:M(Mesh(np.asarray(v,'f4'),np.asarray(f,'u4'))) for n,(v,f) in pickle.load(open('/tmp/wheel_pr.pkl','rb')).items()}
def at(m,x,y,r=0): return flat(m.rotate([0,0,float(r)])).translate([float(x),float(y),0])
A=[at(P['frame'],0,0),at(P['cover'],108,0)]                                                    # stone colour
Bp=[at(P['w1'],0,0),at(P['w2'],68,2),at(P['g1'],0,67),at(P['g2'],67,67),at(P['crank'],135,0),at(P['collar'],152,2),at(P['s1'],135,38),at(P['s2'],150,38),at(P['f1'],135,78),at(P['f2'],150,78),*[at(P['clip1'],166,2+13*i) for i in range(4)]]
for n,q in(('wheel_frame',A),('wheel_parts',Bp)):
    for i in range(len(q)):
        for j in range(i): assert q[i].min_gap(q[j],20.)>3.,(n,i,j,q[i].min_gap(q[j],20.))
    m=add(q); t=tm(m); t.export('../testpiece/%s.stl'%n); print(n,t.extents.round(1).tolist(),'closed',t.is_watertight,'pieces',len(m.decompose()),'cm3 %.1f'%(m.volume()/1000),'surface cm2 %.0f'%(t.area/100))
fx=[at(P['s1'],0,0),at(P['s2'],14,0)]+[at(P['clip1'],28,i*12) for i in range(3)]; m=add(fx); t=tm(m); t.export('../testpiece/wheel_fix.stl'); print('wheel_fix',t.extents.round(1).tolist(),t.is_watertight,len(m.decompose()),'cm3 %.1f'%(m.volume()/1000))
D=build(); up=lambda ks,f:tm(add([D[k] for k in ks])).export('/tmp/%s.stl'%f)
up(['frame','cover','f1','f2'],'wa0'); up(['w1','w2','crank','collar','clip1','clip2','s1','s2'],'wa1'); up(['g1','g2'],'wa2')
