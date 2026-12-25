import sys, assemble as Q, clash_stone as C, split, collections
from style import *
from multiprocessing import Pool
UX=-72.; al=split.load(('trees','tray','lid','rock')); A_=add(list(al.values())); bk=split.cut(A_,'back'); md=split.cut(A_,'middle')
def F_():
    F=M()
    for z in(44,104,164): F+=M.cylinder(28,31.4,31.4,128).rotate([-90,0,0]).translate([UX,-20,z])
    return F
def keep():
    x=bk^F_(); return sorted([q for q in x.decompose() if q.volume()>1],key=lambda q:-q.volume())
def wheels(k):
    m=KP[k]; T=Q.tiles(m,60); bad=set()
    for v,b,R,t in Q.GR['lift wheels']:
        for j in(0,):
            W=v@R[j].T+t[j]; lo,hi=W.min(0),W.max(0)
            for d in np.arange(0,16,1.):
                ob=Q.fcl.CollisionObject(b,Q.fcl.Transform(R[j].copy(),(t[j]+[0,d,0]).copy()))
                for a_,b_,o in T:
                    if (a_<hi+[0,d,0]).all() and (b_>lo+[0,d,0]).all():
                        r=Q.fcl.CollisionResult()
                        if Q.fcl.collide(ob,o,Q.fcl.CollisionRequest(),r): bad.add(float(d))
    return k,sorted(bad)
def arm(i):      # shortest way for each arm (without its dowel) out of the back part
    v,b,R,t=Q.GR['arms'][i]; T=Q.TL['back']; best=None
    for j in range(0,144,8):
        W=v@R[j].T+t[j]; lo,hi=W.min(0),W.max(0); memo={}
        def free(p):
            if p not in memo:
                d=np.array(p)*1.; ob=Q.fcl.CollisionObject(b,Q.fcl.Transform(R[j].copy(),(t[j]+d).copy())); memo[p]=not any((a_<hi+d).all() and (b_>lo+d).all() and Q.fcl.collide(ob,o,Q.fcl.CollisionRequest(),Q.fcl.CollisionResult()) for a_,b_,o in T)
            return memo[p]
        if not free((0,0,0)): continue
        par={(0,0,0):None}; dq=collections.deque([(0,0,0)]); end=None
        while dq and len(par)<6000:
            p=dq.popleft()
            if p[1]<=-24: end=p; break
            for s in((0,-1,0),(1,0,0),(-1,0,0),(0,0,1),(0,0,-1)):
                n=(p[0]+s[0],p[1]+s[1],p[2]+s[2])
                if max(abs(n[0]),abs(n[2]))<=26 and n not in par and free(n): par[n]=p; (dq.appendleft if s[1] else dq.append)(n)
        if end:
            path=[]; p=end
            while p: path.append(p); p=par[p]
            return i,lo.round().tolist(),'pose',j,'way out via',path[::-1][::3][:14],len(par)
        best=(j,len(par),min(q[1] for q in par))
    return i,lo.round().tolist(),'NO WAY',best
KP=keep()
if __name__=='__main__':
    with Pool(4) as p:
        a=p.map_async(arm,range(4),1); w=p.map(wheels,range(len(KP)),1)
        for (k,b) in w: print('keeper',k,round(KP[k].volume(),1),np.round(KP[k].bounding_box(),1).tolist(),'touches middle' if (KP[k].translate([0,-.02,0])^md).volume()>.01 else 'loose','wheel blocked at' if b else 'wheel free',b[:4])
        for x in a.get(): print('arm',x)
