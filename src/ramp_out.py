import entry_rig as e; from entry_rig import *
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; from mpl_toolkits.mplot3d.art3d import Poly3DCollection
A,Bk=e.ramp(); B=e.body(); side=lambda m:m.rotate([0,90,0])
P=[]; x=0
for m in(A,Bk):
    q=side(m); b=q.bounding_box(); q=q.translate([x-b[0],-b[1],-b[2]]); P.append(q); x+=b[3]-b[0]+5
for n,q in zip(('ramp_front','ramp_back'),P): t=tm(q); print(n,'watertight',t.is_watertight,t.extents.round(1),'on bed %.0f mm2'%q.slice(.05).area())
pl=M.batch_boolean(P,OP); t=tm(pl); t.export(O+'steeper_ramp.stl'); print('plate',t.extents.round(1),'cm3 %.2f'%(t.volume/1000)); n=t.face_normals; c=t.triangles_center; print('overhang over 50 deg from vertical, mm2: %.1f'%t.area_faces[(n[:,2]<-.77)&(c[:,2]>.2)].sum())
print('strip %.1f wide in a %.1f slot'%(2*e.RW,4.0),'overlap with body',round((A^B).volume()+(Bk^B).volume(),3))
f=plt.figure(figsize=(11,6.4),dpi=140); ax=f.add_axes([.02,.02,.96,.9])
def fill(m,x0,col,al=1,lw=0):
    s=m.rotate([0,0,90]).rotate([90,0,0]) if 0 else None
from shapely.geometry import Polygon
from shapely.ops import unary_union
def cut(m,xx):      # outline in the y,z plane at this x
    r=m.translate([-xx,0,0]).transform([[0,1,0,0],[0,0,1,0],[1,0,0,0]]); return r.slice(0.).to_polygons()
def draw(m,xx,col,z=1):
    from matplotlib.path import Path; from matplotlib.patches import PathPatch
    v=[];k=[]
    for p in cut(m,xx): p=np.asarray(p); v+=p.tolist()+[p[0].tolist()]; k+=[Path.MOVETO]+[Path.LINETO]*(len(p)-1)+[Path.CLOSEPOLY]
    ax.add_patch(PathPatch(Path(v,k),fc=col,ec='none',zorder=z))
draw(B,0,'#cfd8a0'); draw(e.screw(),0,'#9fb3b8',2); draw(A,0,'#e8742a',3); draw(Bk,0,'#f0a868',3)
for y in(-19.5,-45,-75): ax.add_patch(plt.Circle((y,float(e.rampc(y))),4,fc='#5b6066',zorder=4))
ys=np.linspace(-88,-15,50); ax.plot(ys,feed(ys),'--',c='#7a8450',lw=1.3,zorder=5)
ax.text(-62,25.8,'old track, 4°',color='#5d6636',fontsize=12); ax.text(-73,55.2,'9°',fontsize=14,weight='bold',color='#c2551a'); ax.text(-34,47.5,'15°',fontsize=14,weight='bold',color='#c2551a'); ax.text(-2.9,55,'screw',fontsize=12,color='#456')
ax.set_xlim(-94,22); ax.set_ylim(20,82); ax.set_aspect('equal'); ax.axis('off'); ax.set_title('Side cut through the rig with the ramp in (orange)',loc='left',fontsize=15,weight='bold')
f.savefig('../testpiece/steeper_ramp.png',facecolor='white')
