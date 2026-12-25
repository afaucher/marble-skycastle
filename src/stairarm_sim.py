import re,sys,numpy as np,json
from multiprocessing import Pool
import test_tip as tt
from stairarm import arm,props
PR={}
_old=tt.model
def model(p,n=14):
    s=_old(p|dict(cw=1e-6),n)
    for i in range(4):
        sg=1 if i%2==0 else -1; Mx,C,J,_=PR[(p['cx'],min(i,1))]; F=np.diag([sg,1,1]); c=F@C; I=F@J@F
        ine=f'<inertial pos="{c[0]} {c[1]} {c[2]}" mass="{Mx}" fullinertia="{I[0,0]} {I[1,1]} {I[2,2]} {I[0,1]} {I[0,2]} {I[1,2]}"/>'
        s=re.sub(rf'(<body name="T{i}"[^>]*>)',lambda m:m.group(1)+ine,s)
    return s
tt.model=model
def init(P): PR.update(P)
def go(p): return tt.run(p,T=11,n=5)[0]
if __name__=='__main__':
    B=dict(cw=2.1,rest=4,tip=32,L=27,damp=300,dt=1.765,feed=1,zf=1.5); CX=[float(x) for x in sys.argv[1:]]
    P={(cx,b):props(arm(b,cx),cx) for cx in CX for b in(0,1)}
    J=[B|dict(cx=cx,mu=mu,v=v,tx=tx,ty=ty) for cx in CX for mu,v in((.15,250),(.35,80)) for tx,ty in((1,0),(-1,0),(0,1),(0,-1))]
    with Pool(4,init,(P,)) as pool:
        for r in pool.imap(go,J): q=r['p']; print({k:q[k] for k in('cx','mu','v','tx','ty')},'in',r['inn'],'out',r['out'],'fell',r['fell'],'transit',r['transit'],flush=True)
