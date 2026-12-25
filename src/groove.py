# distance from ball centre line to the nearest stone below it, along every road (should be 4.0)
import json,base64,trimesh
from style import *
T=np.load('../out/tracks2.npz'); P=json.load(open('../style/castle.json'))['parts']
for k,n in(('p0','high bridge'),('p1','viaduct'),('p2','spiral road'),('ret','return bridge')):
    p=[q for q in P if q['n']==n][0]; v=np.frombuffer(base64.b64decode(p['v']),'<i2').reshape(-1,3)/100.; f=np.frombuffer(base64.b64decode(p['f']),'<u4').reshape(-1,3)
    c=T[k][::6]; d=trimesh.proximity.closest_point(trimesh.Trimesh(v,f,process=False),c)[1]
    print(n,'groove to ball centre: median %.2f'%np.median(d),'min %.2f'%d.min(),'below 3.9 at',np.round(c[d<3.9]).astype(int).tolist()[:8])
