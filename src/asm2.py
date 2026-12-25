import assemble as Q, clash_stone as C, split
from style import *
al=split.load(('trees',)); ST={n:split.cut(m,'back') for n,m in al.items() if n not in('tray','lid','rock')}
print('--- lift gears: stone of the back part in the way when they leave towards -y')
F=M()
for v,b,R,t in Q.GR['lift gears']:
    W=v@R[0].T+t[0]; lo,hi=W.min(0),W.max(0); print('gear',lo.round(1).tolist(),hi.round(1).tolist())
    r=max(hi[0]-lo[0],hi[2]-lo[2])/2+.3; c=(lo+hi)/2; F+=M.cylinder(lo[1]+20,r,r,96).rotate([-90,0,0]).translate([c[0],-20,c[2]])
for n,m in ST.items():
    x=m^F
    for q in sorted(x.decompose(),key=lambda q:-q.volume())[:9]:
        if q.volume()>2: print(n,round(q.volume()),np.round(q.bounding_box(),1).tolist())
print('--- lowering onto the box'); 
A_=add([m.trim_by_plane([0,0,1],0) for n,m in al.items() if n not in('tray','lid')]); CA=Q.tiles(A_); BO=Q.tiles(al['tray'])+Q.tiles(al['lid'])
def test(G,ST_,s):
    h={}
    for v,b,R,t in G:
        if len(R)==1: R=[R[0]]*144; t=[t[0]]*144
        W=v@R[0].T+t[0]; lo,hi=W.min(0),W.max(0)
        for d in list(np.arange(.5,8,.5))+list(range(8,60,2)):
            ob=Q.fcl.CollisionObject(b,Q.fcl.Transform(R[0].copy(),(t[0]+[0,0,s*d]).copy()))
            for a_,b_,o in ST_:
                if (a_<hi+[0,0,s*d]).all() and (b_>lo+[0,0,s*d]).all():
                    r=Q.fcl.CollisionResult()
                    if Q.fcl.collide(ob,o,Q.fcl.CollisionRequest(num_max_contacts=20,enable_contact=True),r):
                        for x in r.contacts: k=tuple((np.array(x.pos)-[0,0,s*d]).round(-1).astype(int).tolist()); h.setdefault(k,set()).add(d)
    return sorted([(k,min(v),max(v)) for k,v in h.items()],key=lambda q:-q[2])[:14]
print('base gears stay, castle lifts off them:',test(Q.GR['base gears'],CA,-1))
print('camshaft lifts out of the box:',test(Q.GR['camshaft'],BO,1)); 
for g in('lift wheels','lift gears','screw','pistons','arms'): print(g,test(Q.GR[g],BO,1))
