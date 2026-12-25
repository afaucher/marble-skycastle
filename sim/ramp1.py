"""One printed ball at a time on the rig as printed (v3 screw, 0.2 mm layers): how much rolling drag makes it stall, and where?"""
from rig import *
def one(a):
    g,mu,crr,y,z,rpmT=a; nm='k_'+'_'.join(str(x).replace('.bin','') for x in a); open(nm+'.txt','w').write('1 0 0.05 %.3f %.3f 0 0 0\n'%(y,z))
    subprocess.run(['./balls2','rg_%s.bin'%g,nm+'.txt',nm+'.bin',str(rpmT),'0','0',str(mu),str(crr),'.5','2.5e-5','.3']); t,X,_=load(nm+'.bin'); os.remove(nm+'.bin'); os.remove(nm+'.txt')
    P=X[:,0,:3]; i=int(np.argmax(P[:,2]>ZF+12)) if (P[:,2]>ZF+12).any() else None; j=int(np.argmax(P[:,1]>-19)) if (P[:,1]>-19).any() else None
    return a,None if i is None else round(float(t[i]),1),None if j is None else round(float(t[j]),1),P[-1].round(1).tolist()
def table(J,T):
    with Pool(4) as p: r=p.map(one,J,chunksize=1)
    k={}
    for a,i,j,e_ in r: k.setdefault(a[:3],[]).append((a[3],i,j,e_[1]))
    for q,v in k.items(): print(q[0],'friction',q[1],'drag',q[2],'| on the screw %d of %d'%(sum(x[1] is not None for x in v),len(v)),'| seconds waiting at the screw',[None if x[1] is None or x[2] is None else round(x[1]-x[2],1) for x in v],'| stalled at y',[x[3] for x in v if x[1] is None],flush=True)
if __name__=='__main__':
    table([('L',mu,c,y,feed(y)+4.3,9) for mu,c in((.35,.02),(.35,.04),(.35,.055),(.35,.07),(.35,.09),(.2,.055)) for y in(-22,-30.7,-44)],9)
