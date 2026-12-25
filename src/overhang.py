# finished stone: how much downward-facing area is flatter than 70 deg from vertical, for the marble runs and their vaults
import json,base64
from style import *
T=dict(np.load('../out/tracks2.npz')); C=np.concatenate([c for c in T.values()]); G={}
for p in json.load(open('../style/castle.json'))['parts']:
    v=np.frombuffer(base64.b64decode(p['v']),'<i2').reshape(-1,3)/100.; f=np.frombuffer(base64.b64decode(p['f']),'<u4').reshape(-1,3); G[p['n']]=M(Mesh(v.astype('f4'),f.astype('u4')))
print(list(G)); U=add([g for n,g in G.items() if n not in('trees','tray','lid','rock')])
from scipy.spatial import cKDTree
m=tm(U); n=m.face_normals; c=m.triangles_center; a=m.area_faces; d,i=cKDTree(C[:,:2]).query(c[:,:2],k=60); near=np.zeros(len(c),bool)
for j in range(60): dz=c[:,2]-C[i[:,j],2]; near|=(d[:,j]<6.6)&(dz<-3.5)&(dz>-22)
down=near&(n[:,2]<-.05); ang=90-np.degrees(np.arccos(np.clip(-n[:,2],-1,1))); ang=np.degrees(np.arcsin(np.clip(-n[:,2],0,1)))
tot=a[down].sum(); print('underside mm2 %.0f'%tot,{k:'%.1f%%'%(100*a[down&(ang>k)].sum()/tot) for k in(60.5,65,70)})
b=down&(ang>70); H={}
for q,w in zip(c[b],a[b]): t=tuple((q/15).round().astype(int)*15); H[t]=H.get(t,0)+w
print('largest flat spots',[(tuple(int(x) for x in k),round(v)) for k,v in sorted(H.items(),key=lambda x:-x[1])[:10]])
