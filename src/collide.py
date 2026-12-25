"""Every moving mesh in the viewer against every other mesh, over 6 s of motion (144 poses)."""
import json, numpy as np, fcl, sys, collections
from multiprocessing import Pool
D=json.load(open('../out/scene.json')); C=np.array([[1,0,0],[0,0,-1],[0,1,0.]])      # viewer -> machine axes
G=[]
for o in D:
    v=np.array(o['p']).reshape(-1,3); f=np.array(o['i'] or np.arange(len(v))).reshape(-1,3); v,inv=np.unique(v.round(3),axis=0,return_inverse=True); f=inv.reshape(-1)[f]; f=f[(f[:,0]!=f[:,1])&(f[:,1]!=f[:,2])&(f[:,0]!=f[:,2])]
    M=np.array(o['m']).reshape(-1,4,4).transpose(0,2,1); M=np.einsum('ij,njk->nik',np.block([[C,np.zeros((3,1))],[np.zeros((1,3)),np.ones((1,1))]]),M)
    b=fcl.BVHModel(); b.beginModel(len(v),len(f)); b.addSubModel(v,f); b.endModel()
    c=np.array([v.min(0),v.max(0)]); K=np.array([[c[i,0],c[j,1],c[k,2],1] for i in(0,1) for j in(0,1) for k in(0,1)]); W=np.einsum('nij,kj->nki',M,K)[:,:,:3]
    G.append(dict(k=o['k'],n=o['n'],M=M,b=b,lo=W.min(1),hi=W.max(1),v=v))
mov=[i for i,g in enumerate(G) if len(g['M'])>1 or g['k'] in('power','teal')]; T=max(len(g['M']) for g in G)
def tf(g,t):
    m=g['M'][min(t,len(g['M'])-1)]; s=np.linalg.norm(m[:3,0]); return m
S={}
for i,g in enumerate(G):                       # bake scale (some gears are scaled) into the mesh
    s=np.linalg.norm(g['M'][0][:3,:3],axis=0)
    if abs(s-1).max()>1e-4:
        o=D[i]; v=np.array(o['p']).reshape(-1,3)*s; f=np.array(o['i'] or np.arange(len(v))).reshape(-1,3); b=fcl.BVHModel(); b.beginModel(len(v),len(f)); b.addSubModel(v,f); b.endModel(); g['b']=b; g['M'][:,:3,:3]/=s
def obj(g,t): m=g['M'][min(t,len(g['M'])-1)]; return fcl.CollisionObject(g['b'],fcl.Transform(m[:3,:3].copy(),m[:3,3].copy()))
def cen(g,t): j=min(t,len(g['M'])-1); return (g['lo'][j]+g['hi'][j])/2
def work(ts):
    R={}
    for t in ts:
        lo=np.array([g['lo'][min(t,len(g['lo'])-1)] for g in G]); hi=np.array([g['hi'][min(t,len(g['hi'])-1)] for g in G]); done=set()
        for i in mov:
            c=np.where(np.all((lo<hi[i])&(hi>lo[i]),axis=1))[0]
            for j in c:
                a,b=min(i,j),max(i,j)
                if i==j or (a,b) in done: continue
                done.add((a,b))
                r=fcl.CollisionResult(); fcl.collide(obj(G[a],t),obj(G[b],t),fcl.CollisionRequest(num_max_contacts=400,enable_contact=True),r)
                if r.is_collision:
                    q=np.array([x.pos for x in r.contacts]); e=q.max(0)-q.min(0); R.setdefault((a,b),[]).append((t,len(q),q.mean(0).round(1).tolist(),e.round(1).tolist()))
    return R
if __name__=='__main__':
    print('meshes',len(G),'moving',len(mov),'poses',T)
    with Pool(4) as p: RR=p.map(work,[range(i,T,8) for i in range(8)])
    A={}
    for r in RR:
        for k,v in r.items(): A.setdefault(k,[]).extend(v)
    H=collections.OrderedDict()
    def conc(a,b):                       # parts of one rotating body: same centre while turning together
        return G[a]['k'] in('power','teal') and G[b]['k'] in('power','teal') and np.linalg.norm(cen(G[a],0)-cen(G[b],0))<6 or (G[a]['k'],G[b]['k'])==('teal','teal') and len(G[a]['M'])>1 and np.abs(np.linalg.inv(G[a]['M'][0])@G[b]['M'][0]-np.linalg.inv(G[a]['M'][9%len(G[a]['M'])])@G[b]['M'][9%len(G[b]['M'])]).max()<1e-3 or {G[a]['k'],G[b]['k']}<={'arm','ba'} and len(G[a]['M'])>1 and np.abs(np.linalg.inv(G[a]['M'][0])@G[b]['M'][0]-np.linalg.inv(G[a]['M'][9])@G[b]['M'][9]).max()<1e-3
    A={k:v for k,v in A.items() if not conc(*k)}
    CS=lambda g:g['k']=='power' and abs(cen(g,0)[1]+57)<7
    A={k:v for k,v in A.items() if not(CS(G[k[0]]) and CS(G[k[1]]))}
    for (a,b),v in A.items():
        x=max(v,key=lambda q:np.prod(np.array(q[3])+.05)); key=(G[a]['k']+(':'+G[a]['n'] if G[a]['n'] else ''),G[b]['k']+(':'+G[b]['n'] if G[b]['n'] else ''),a in mov and b in mov)
        H.setdefault(key,[]).append((a,b,len(v),x[2],x[3],cen(G[a],x[0]).round(0).tolist(),cen(G[b],x[0]).round(0).tolist()))
    for k,L in sorted(H.items()):
        L.sort(key=lambda q:-np.prod(np.array(q[4])+.05)); print('\n%s x %s %s: %d pairs'%(k[0],k[1],'(both move)' if k[2] else '',len(L)))
        for q in L[:int(sys.argv[1]) if len(sys.argv)>1 else 6]: print('   #%d #%d in %d/%d poses, at %s spread %s  A@%s B@%s'%q[:3:1] if 0 else '   #%d #%d %d poses at %s spread %s A@%s B@%s'%q)
