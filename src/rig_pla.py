from rig_sim import *
if __name__=='__main__':
    B=dict(T=30,d=.00118)
    with Pool(3) as q:
        for p,u,l,j,s,a,k,mx,t in q.imap(go,[B|x for x in(dict(mu=.25),dict(mu=.35),dict(mu=.35,ty=-1),dict(mu=.4),dict(mu=.3,r=4.08),dict(mu=.3,r=3.92))]): print(p,'lifts',u,'turns %.1f lost %d jams %d (%.1fs) p99 %.2f max %.2f'%(t,l,j,s,k,mx),flush=True)
