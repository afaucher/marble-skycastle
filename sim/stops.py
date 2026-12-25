import sys; from sect import *
import fcl
def bvh(T): b=fcl.BVHModel(); v=T.reshape(-1,3); f=np.arange(len(v)).reshape(-1,3); b.beginModel(len(v),len(f)); b.addSubModel(v,f); b.endModel(); return b
S=B[0][2]; S=S[(S[:,:,0].max(1)>40)&(S[:,:,2].max(1)>55)]; o=fcl.CollisionObject(bvh(S))
for j in range(5,9):
    r=[]
    for a in list(range(-12,60,2)):
        c=fcl.CollisionResult(); n=fcl.collide(fcl.CollisionObject(bvh(pose(j,0,np.radians(a)))),o,fcl.CollisionRequest(num_max_contacts=30,enable_contact=True),c); r.append((a,np.mean([x.pos for x in c.contacts],0).round().astype(int).tolist() if n else None))
    print('arm',j-4,'free from',min(a for a,x in r if x is None and 0<=a),'to',max(a for a,x in r if x is None),'touch:',[(a,x) for a,x in r if x is not None and a in(-10,0,2,34,36,40,44,50)])
