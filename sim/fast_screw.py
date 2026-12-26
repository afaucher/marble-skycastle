"""Hand-cranked screw rig turned too fast: where do balls get out?  python fast_screw.py now fix"""
from rig import *
ms,mp=2.104,.3; RP=(240,300); CAPZ=[0,0,0]
def bodies(k):
    b=[tri(e.body()),tri(e.cap_())]
    if k!='now': b.append(tri(e.keeper()))
    return np.concatenate(b)
def one(a):
    g,rpm,mat,mu,cr,tx,seed=a; nm='fs_%s_%d_%s_%g_%d_%d'%(g,rpm,mat,mu,tx,seed); fn=nm+'.txt'
    open(fn,'w').write(''.join('1 0 %.2f %.3f %.3f 0 0 0\n'%(.1*(-1)**(i+seed),-24-.7*seed-8.3*i,feed(-24-8.3*i)+4.3) for i in range(6)))
    subprocess.run(['./balls2','fs_%s@%d.bin'%(g,rpm),fn,nm+'.bin','%g'%min(14,max(6,600/rpm)),'0' if abs(tx)<20 else str(np.sign(tx)*(abs(tx)-20)),str(tx) if abs(tx)<20 else '0',str(mu),str(cr),'.6','2e-5',str(ms if mat=='steel' else mp)]); t,X,_=load(nm+'.bin'); os.remove(nm+'.bin'); os.remove(fn); out=[]; top=0.
    for i in range(X.shape[1]):
        p=X[:,i,:3]; q=np.where((np.abs(p[:,0])>4.6)&(np.hypot(p[:,0],p[:,1])>17.2)|(p[:,2]>ZE+9.2))[0]; h=p[(p[:,1]<-14)&(p[:,2]>70),2]; top=max(top,h.max() if len(h) else 0)
        if len(q): out.append((round(float(t[q[0]]),2),p[max(q[0]-1,0)].round(1).tolist()))
    up=sum(int(np.sum(np.diff((X[:,i,2]>74).astype(int))==1)) for i in range(X.shape[1])); return a,up,out,top
if __name__=='__main__':
    J=[]      # screw loose: 1 mm high and .3 mm towards the way out
    for k in sys.argv[1:]:
        for r in RP:
            write('fs_%s@%d.bin'%(k,r),bodies(k),tri(e.screw().translate([0,-.3,1.])),-r); J+=[(k,r,m,mu,c,tx,s) for m,mu,c in(('steel',.35,.02),('pla',.5,.03)) for tx in(-10,10,-30,30) for s in(0,1,2)]      # tx: rig rocked 10 degrees sideways (+-10) or lengthways (+-30)
    with Pool(4) as p: R=p.map(one,J,chunksize=1)
    for k in sys.argv[1:]:
        for r in RP:
            for m in('steel','pla'):
                q=[x for x in R if x[0][:3]==(k,r,m)]; print(k,'%3d rpm %-5s trips up %d, got out %d, ball centre highest %.1f'%(r,m,sum(x[1] for x in q),sum(len(x[2]) for x in q),max(x[3] for x in q)),'where:',[o[1] for x in q for o in x[2]][:5],flush=True)
