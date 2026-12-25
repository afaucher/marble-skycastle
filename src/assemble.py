"""Can the three parts really slide off? Each step moves one thing straight out along y and looks for collisions with what is still there."""
import split,fcl,sys,time
from style import *
import clash_stone as C
from multiprocessing import Pool
t0=time.time(); A_=add(list(split.load(('trees','tray','lid','rock')).values())); PT={w:split.cut(A_,w) for w in('back','middle','front','frame')}
def tiles(m,s=40):
    k=m.to_mesh(); v=np.asarray(k.vert_properties)[:,:3].astype(float); f=np.asarray(k.tri_verts).astype(int); c=v[f].mean(1); key=np.floor((c+200)/s).astype(int); _,g=np.unique(key,axis=0,return_inverse=True); g=g.reshape(-1); o=[]
    for q in range(g.max()+1): F=f[g==q]; u,i=np.unique(F,return_inverse=True); V=v[u]; o.append((V.min(0),V.max(0),fcl.CollisionObject(C.bvh(V,i.reshape(-1,3)))))
    return o
TL={w:tiles(m) for w,m in PT.items()}
GR={}
for nm,v,b,R,t in C.MV:
    if 'ball' in nm: continue
    GR.setdefault(nm,[]).append((v,b,R,t))
DS=list(np.arange(.5,6,.5))+list(np.arange(6,90,1.5))
def job(a):
    g,part,s,j=a; hit={}      # group g leaves part in direction s (same as the part leaving the other way)
    for v,b,R,t in GR[g]:
        if len(R)==1: R=[R[0]]*144; t=[t[0]]*144
        W=v@R[j].T+t[j]; lo,hi=W.min(0),W.max(0)
        for d in DS:
            T=t[j]+[0,s*d,0]; ob=fcl.CollisionObject(b,fcl.Transform(R[j].copy(),T.copy())); l=lo+[0,s*d,0]; h=hi+[0,s*d,0]
            for a_,b_,o in TL[part]:
                if (a_<h).all() and (b_>l).all():
                    r=fcl.CollisionResult()
                    if fcl.collide(ob,o,fcl.CollisionRequest(num_max_contacts=30,enable_contact=True),r):
                        for x in r.contacts: k=tuple(int(q) for q in (np.array(x.pos)-[0,s*d,0])//8*8+4); hit.setdefault(k,[]).append(d)
    return a,hit
def stone(a,b,s):      # part a leaves part b in direction s
    h={}
    for d in(.3,1,2,4,7,11,16,22,30,40,55,75):
        x=PT[a].translate([0,s*d,0])^PT[b]
        for q in x.decompose():
            if q.volume()>.3: k=tuple(np.round(np.array(q.bounding_box()[:3])-[0,s*d,0]).astype(int).tolist()); h.setdefault(d,[]).append((k,round(q.volume(),1)))
    return h
if __name__=='__main__':
    js=[int(x) for x in sys.argv[1:]] or [0,36,72,108]
    print({k:len(v) for k,v in GR.items()})
    J=[(g,p,s,j) for g in GR for p,s in(('middle',1),('back',-1),('middle',-1),('front',1),('frame',-1),('frame',1)) for j in js if (g in('camshaft','pistons'))==((p,s) in(('middle',-1),('front',1)))]
    res={}
    with Pool(4) as p:
        for (g,w,s,j),h in p.imap_unordered(job,J): res.setdefault((g,w,s),{})[j]=h
    for (g,w,s),r in sorted(res.items()):
        j=min(r,key=lambda k:len(r[k])); h=r[j]; print('%-11s out of %-7s towards %s:'%(g,w,'+y' if s>0 else '-y'),'free' if not h else 'BLOCKED',{k:len(v) for k,v in r.items()},sorted([(k,min(v),max(v)) for k,v in h.items()],key=lambda q:-len(q))[:8])
    for a,b,s in(('back','middle',1),('front','middle',-1),('frame','middle',1),('back','frame',1)): h=stone(a,b,s); print('stone',a,'off',b,'free' if not h else {k:sorted(v,key=lambda q:-q[1])[:4] for k,v in h.items()})
    print('%.0fs'%(time.time()-t0))
