import sys; from style import *; import split
D=split.load(skip=('trees',),extra=True); T=[0,0,0]
def info(m): g=m.to_mesh(); t=np.asarray(g.vert_properties)[:,:3][np.asarray(g.tri_verts)]; n=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]); A=np.linalg.norm(n,axis=1); return np.degrees(np.arcsin(np.clip(-n[:,2]/(A+1e-12),-1,1))),A/2,t.mean(1)
for k,m in D.items():
    a,A,c=info(m); u=c[:,2]>.5; r=[A[u&(a>x)&(a<=y)].sum() for x,y in((60,64.5),(64.5,71),(71,99))]; T=[p+q for p,q in zip(T,r)]; print('%-14s'%k,*['%6.0f'%q for q in r])
print('total 60-64.5 / 64.5-71 / flatter',*['%.0f'%q for q in T])
