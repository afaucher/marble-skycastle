"""New screw shapes against the base that is already printed: lone balls from rest, then a queue."""
from rig import *; import entry_rig_v2 as old
def one(a):
    g,mu,crr,mass,n,tx,ty,rpm,T=a; nm='_'.join('%g'%x if not isinstance(x,str) else x for x in a); fn='rb_%s.txt'%nm
    if n==1: open(fn,'w').write('1 0 0.1 -40 %.3f 0 0 0\n'%(feed(-40)+4.3))
    else: balls(fn,n)
    subprocess.run(['./balls2','rg_%s.bin'%g,fn,'ro_%s.bin'%nm,str(T),str(tx),str(ty),str(mu),str(crr),'.6','2e-5',str(mass)]); t,X,_=load('ro_%s.bin'%nm); os.remove('ro_%s.bin'%nm); os.remove(fn); N=X.shape[1]
    up=sum(int(np.sum(np.diff((X[:,i,2]>74).astype(int))==1)) for i in range(N)); back=sum(int(np.sum(np.diff(((X[:,i,1]<-60)&(X[:,i,2]>66)).astype(int))==1)) for i in range(N))
    return a,up,back,int((X[:,:,2].min(0)<26).sum()),float(X[:,:,3].max())
ms,mp=2.104,.3
def suite(shapes,rpms=(20,),tilts=((0,0),(0,1),(1,0))):
    B=tri(e.body()); J=[]
    for nm,m in shapes.items():
        for r in rpms:
            g='%s@%d'%(nm,r); write('rg_%s.bin'%g,B,tri(m),-r)
            J+=[(g,mu,cr,ma,n,tx,ty,r,18*20/r if n==1 else 24*20/r) for n in(1,7) for mu,cr,ma in((.2,.008,ms),(.35,.02,mp),(.45,.04,mp)) for tx,ty in tilts]
    with Pool(4) as p: r=p.map(one,J,chunksize=1)
    for g in dict.fromkeys(j[0] for j in J):
        for n in(1,7):
            q=[x for x in r if x[0][0]==g and x[0][4]==n]; print(g,'lone ball ' if n==1 else 'queue of 7','| laps up',[x[1] for x in q],'| rolled back out',[x[2] for x in q],'| lost',sum(x[3] for x in q),'| peak N %.2f'%max(x[4] for x in q),flush=True)
if __name__=='__main__':
    t0=time.time() if 'time' in globals() else 0
    suite(dict(printed=old.screw(),bowl_only=e.screw(RO=13.,re=1.,dish=0.),both=e.screw(),steeper=e.screw(dish=.2,cone=.2)))
