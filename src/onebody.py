# is all the stone joined up? pieces are linked when they overlap; counts what is not tied to the deck
import json,base64,sys
from style import *
G=[]
for p in json.load(open('../style/castle.json'))['parts']:
    if p['n'] in('trees','tray'): continue
    v=np.frombuffer(base64.b64decode(p['v']),'<i2').reshape(-1,3)/100.; f=np.frombuffer(base64.b64decode(p['f']),'<u4').reshape(-1,3)
    for q in M(Mesh(v.astype('f4'),f.astype('u4'))).decompose():
        if q.volume()>.5: G.append((p['n'],q,np.array(q.bounding_box())))
n=len(G); par=list(range(n))
def find(i):
    while par[i]!=i: i=par[i]
    return i
for i in range(n):
    for j in range(i):
        if find(i)==find(j): continue
        a,b=G[i][2],G[j][2]
        if (a[:3]<b[3:]+.05).all() and (b[:3]<a[3:]+.05).all() and (G[i][1].min_gap(G[j][1],.06)<.05): par[find(i)]=find(j)
r={}
for i in range(n): r.setdefault(find(i),[]).append(i)
for g in sorted(r.values(),key=lambda g:-sum(G[i][1].volume() for i in g)): print(len(g),'pieces',round(sum(G[i][1].volume() for i in g)),sorted({G[i][0] for i in g}),[np.round(G[i][2]).astype(int).tolist() for i in g[:3]] if len(g)<4 else '')
