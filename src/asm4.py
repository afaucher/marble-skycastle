# with the four forks taken out of the back part, do arm + fork come straight out?
import assemble as Q, split
from style import *
A_=add(list(split.load(('trees','tray','lid','rock')).values())); bk=split.cut(A_,'back'); XL,XR,ZT,DZ=64.,100.,181.,31.
for i in range(4):
    x=XL if i%2==0 else XR; z=ZT-i*DZ; s=1 if i%2==0 else -1
    n=0; fk=box(*sorted((x-7*s,x+26*s)),6.5,20.8,z-5,z+5)
    v,b,R,t=Q.GR['arms'][i]; T=Q.tiles(bk-fk); 
    for j in(0,36,72):
        h={}
        W=v@R[j].T+t[j]; lo,hi=W.min(0),W.max(0)
        for d in np.arange(0,40,1.):
            ob=Q.fcl.CollisionObject(b,Q.fcl.Transform(R[j].copy(),(t[j]-[0,d,0]).copy()))
            for a_,b_,o in T:
                if (a_<hi-[0,d,0]).all() and (b_>lo-[0,d,0]).all():
                    r=Q.fcl.CollisionResult()
                    if Q.fcl.collide(ob,o,Q.fcl.CollisionRequest(num_max_contacts=20,enable_contact=True),r):
                        for c in r.contacts: h.setdefault(tuple(((np.array(c.pos))//4*4+2).astype(int).tolist()),set()).add(float(d))
        print('arm',i,'pose',j,lo.round(1).tolist(),hi.round(1).tolist(),'free' if not h else sorted([(k,min(v_),max(v_)) for k,v_ in h.items()],key=lambda q:-q[2])[:8])
