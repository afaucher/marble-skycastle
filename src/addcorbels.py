# put the corbels found by selfsup.py into the castle, then rebuild
import json,base64
from style import *
P=json.load(open('../style/castle.json')); g=[]
for W in('back','middle','front'):
    z=np.load(f'../out/fill_{W}.npz')
    if len(z['f']): g.append(M(Mesh(z['v'].astype('f4'),z['f'].astype('u4'))))
z=np.load('../out/forbid.npz'); FB=M(Mesh(z['v'].astype('f4'),z['f'].astype('u4'))); m=add(g).simplify(.08)-FB; m-=add([FB.translate(list(d)) for d in((.12,0,0),(-.12,0,0),(0,.12,0),(0,-.12,0))]); import split; R_=add(list(split.load(('trees','tray','lid','corbels')).values())); m=add([q for q in m.decompose() if q.volume()>8 or (q.volume()>.05 and (q^R_).volume()>1e-4) or q.min_gap(R_,.05)<.005]); k=m.to_mesh(); v=np.asarray(k.vert_properties)[:,:3]; f=np.asarray(k.tri_verts)
st=[p for p in P['parts'] if p['n']=='castle'][0]; d={a:b for a,b in st.items() if a not in('n','v','f')}
P['parts']=[p for p in P['parts'] if p['n']!='corbels']+[dict(d,n='corbels',v=base64.b64encode(np.round(v*100).astype('<i2').tobytes()).decode(),f=base64.b64encode(f.astype('<u4').tobytes()).decode())]
json.dump(P,open('../style/castle.json','w')); print('corbels %.0f mm3'%m.volume(),len(f),'triangles; keys',list(d))
