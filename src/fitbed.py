import json,base64,numpy as np
from scipy.spatial import ConvexHull
import split; from style import *
def ex(m): v=np.asarray(m.to_mesh().vert_properties)[:,:2]; return v[ConvexHull(v).vertices]
D=split.load(skip=(),extra=True); core=add([v for k,v in split.load().items()]); P={w:split.cut(core,w) for w in('back','middle','front')}; P['back without rock']=split.cut(add([v for k,v in split.load().items() if k!='rock']),'back'); P['tray']=D['tray']; P['lid']=D['lid']
for k,m in P.items():
    b=m.bounding_box(); h=ex(m); best=(1e9,)
    for a in np.arange(0,90,.5):
        c,s=np.cos(np.radians(a)),np.sin(np.radians(a)); q=np.ptp(h@np.array([[c,-s],[s,c]]).T,axis=0); best=min(best,(q.max(),a,q.round(1).tolist()))
    print(k,'size',[round(b[i+3]-b[i],1) for i in range(3)],'smallest square bed %.1f at %.1f deg'%best[:2],best[2])
r=D['rock']; print('rock',[ [round(x) for x in q.bounding_box()] for q in sorted(r.decompose(),key=lambda q:-q.volume())[:14]],'vol cm3 %.0f'%(r.volume()/1000),'rest %.0f'%(P['back without rock'].volume()/1000))
