import assemble as Q, split, collections, sys
from style import *
from multiprocessing import Pool
A_=add(list(split.load(('trees','tray','lid')).values())); bk=split.cut(A_,'back'); G=Q.GR['lift gears']
SL=bk^box(-140,60,7.3,13.7,0,240)
def go(i):
    v,b,R,t=G[3*i]; T=Q.tiles(SL); W=v@R[0].T+t[0]; lo,hi=W.min(0),W.max(0); c=(lo+hi)/2; z=[44.,104.,164.][i]
    V=M.cylinder(5.3,31.15,31.15,96).rotate([-90,0,0]).translate([0,7.85,0])+M.cylinder(6.1,4.6,4.6,40).rotate([-90,0,0]).translate([0,7.45,0]); k=V.to_mesh(); bb=C_.bvh(np.asarray(k.vert_properties)[:,:3].astype(float),np.asarray(k.tri_verts).astype(int))
    def hit(p,full=0):
        o=Q.fcl.CollisionObject(bb,Q.fcl.Transform(np.eye(3),np.array([-72.+p[0],0,z+p[1]]))); h=[]
        for a_,b_,s in T:
            if a_[0]<-72+p[0]+32 and b_[0]>-72+p[0]-32 and a_[2]<z+p[1]+32 and b_[2]>z+p[1]-32:
                r=Q.fcl.CollisionResult()
                if Q.fcl.collide(o,s,Q.fcl.CollisionRequest(num_max_contacts=30,enable_contact=True),r):
                    if not full: return True
                    h+=[tuple((np.array(x.pos)//4*4+2).astype(int).tolist()) for x in r.contacts]
        return sorted(set(h)) if full else False
    if hit((0,0)): return i,'stuck at rest',hit((0,0),1)
    par={(0,0):None}; dq=collections.deque([(0,0)]); end=None; wall=collections.Counter()
    while dq:
        p=dq.popleft()
        if np.hypot(*p)>66 : end=p; break
        for s in((1,0),(-1,0),(0,1),(0,-1)):
            n=(p[0]+s[0],p[1]+s[1])
            if n in par: continue
            if hit(n): wall[n]+=1; continue
            par[n]=p; dq.append(n)
    if end:
        path=[]; p=end
        while p: path.append(p); p=par[p]
        return i,'WAY OUT',path[::-1][::6],len(par)
    q=np.array(list(par)); out=[]
    for d in((-1,0),(1,0),(0,1),(0,-1)):
        s=0
        while tuple((np.array(d)*(s+1)).tolist()) in par: s+=1
        out.append((d,s,hit((d[0]*(s+1),d[1]*(s+1)),1)[:10]))
    return i,'closed in',len(par),q.min(0).tolist(),q.max(0).tolist(),out
import clash_stone as C_
if __name__=='__main__':
    with Pool(3) as p:
        for r in p.imap(go,range(3)): print(r)
