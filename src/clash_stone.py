"""Every REAL moving mesh against every stone part: exact collisions in all 144 poses (6 s), and smallest gap in every 4th pose."""
import json,base64,numpy as np,fcl
from multiprocessing import Pool
from envelope import load,group
def bvh(v,f): b=fcl.BVHModel(); b.beginModel(len(v),len(f)); b.addSubModel(v,f); b.endModel(); return b
P=json.load(open('../style/castle.json'))['parts']; ST=[]
for p in P:
    if p['m'] not in('stone','rock','base','lid','cap'): continue
    v=np.frombuffer(base64.b64decode(p['v']),'<i2').reshape(-1,3)/100.; f=np.frombuffer(base64.b64decode(p['f']),'<u4').reshape(-1,3).astype(int)
    A=v[f]; c=A.mean(1); key=np.floor((c+200)/40).astype(int); _,g=np.unique(key,axis=0,return_inverse=True); g=g.reshape(-1)     # 40 mm tiles keep the box test tight
    for q in range(g.max()+1): F=f[g==q]; u,inv=np.unique(F,return_inverse=True); V=v[u]; ST.append((p['n'],V.min(0),V.max(0),fcl.CollisionObject(bvh(V,inv.reshape(-1,3)))))
MV=[]
for g in load():
    o=g['o']
    if not g['mov'] and o['k'] not in('power','teal'): continue
    f=np.array(o['i'] or np.arange(len(g['v']))).reshape(-1,3); s=np.linalg.norm(g['R'][0],axis=0); v=g['v']*s; g['R']=g['R']/s; nm='rolling balls' if o['k'] in('ba','bb') and np.ptp(g['t'],axis=0).max()>14 else group(o,g['W0'])
    if nm=='rolling balls': c0=v.mean(0); v=c0+(v-c0)*(3.8/4)      # balls rest ON the stone now: a hit means more than 0.2 mm into it
    MV.append((nm,v,bvh(v,f),g['R'],g['t']))
lo=np.array([s[1] for s in ST]); hi=np.array([s[2] for s in ST])
def work(k):
    H={}; N={}
    for i in range(k,len(MV),16):
        nm,v,b,R,t=MV[i]
        for j in range(len(R)):
            W=v@R[j].T+t[j]; a,c=W.min(0),W.max(0); ob=fcl.CollisionObject(b,fcl.Transform(R[j].copy(),t[j].copy())); m=4 if j%4==0 else 0
            for q in np.where(np.all((lo<c+m)&(hi>a-m),axis=1))[0]:
                key=(nm,ST[q][0]); r=fcl.CollisionResult()
                if fcl.collide(ob,ST[q][3],fcl.CollisionRequest(num_max_contacts=20,enable_contact=True),r): H.setdefault(key,[]).append((j,np.mean([x.pos for x in r.contacts],0).round(1).tolist(),i))
                elif m:
                    r=fcl.DistanceResult(); d=fcl.distance(ob,ST[q][3],fcl.DistanceRequest(enable_nearest_points=True),r)
                    if d<N.get(key,(9,))[0]: N[key]=(d,j,ST[q][1].tolist(),np.array(r.nearest_points).tolist(),i)
    return H,N
if __name__=='__main__':
    import time; t0=time.time(); print('moving meshes',len(MV),'stone tiles',len(ST)); H={}; N={}
    with Pool(4) as p:
        for h,n in p.imap_unordered(work,range(16)):
            for k,v in h.items(): H.setdefault(k,[]).extend(v)
            for k,v in n.items(): N[k]=min(N.get(k,v),v,key=lambda q:q[0])
    print('HITS',len(H)); [print('  ',k,'poses',len({x[0] for x in v}),'e.g.',v[0][1],v[len(v)//2][1]) for k,v in H.items()]
    out=[]
    for k,v in sorted(N.items(),key=lambda q:q[1][0]):
        if k in H or k[0]=='rolling balls' and k[1] in('high bridge','viaduct','spiral road','return bridge'): continue
        if k[0]=='rolling balls': v=(v[0]-.2,)+tuple(v[1:])
        q=np.array(v[3]); R,t=MV[v[4]][3],MV[v[4]][4]; b=np.array([v[2],v[2]]); cand=[x for x in q]; print('  gap %.2f'%v[0],k,'pose',v[1],q.round(1).tolist()); out.append(dict(a={'balls':'Counterweights','rolling balls':'Rolling balls'}.get(k[0],k[0].capitalize()),b={'castle':'castle walls'}.get(k[1],k[1]),d=round(v[0],2),t=round(v[1]/24,3),p=q[1].round(1).tolist()))
    json.dump([o for o in out if o['d']<3 and not(o['a']=='Rolling balls' and o['d']<.25)],open('../out/gaps.json','w')); print('%.0fs'%(time.time()-t0))
