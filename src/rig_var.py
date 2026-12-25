from rig_sim import *
if __name__=='__main__':
    with Pool(4) as q:
        for p,u,l,j,s,a,k,mx,t in q.imap(go,[dict(T=50,mu=m,tx=tx,ty=ty) for m,tx,ty in((.2,0,0),(.3,0,-1),(.2,0,-1),(.3,0,1))]): print(p,'lifts',u,'turns %.1f lost %d jams %d (%.1fs) p99 %.1f max %.1f'%(t,l,j,s,k,mx),flush=True)
