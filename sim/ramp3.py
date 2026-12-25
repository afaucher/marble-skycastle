"""Chosen ramp, harder: must reach the top (z>74). lone balls and queues of 10, printed and steel, tilts, speeds, a ramp 0.3 too high or low."""
from ramp2 import *
def run(a):
    nm,g,n,mu,c,ma,tx,ty,T=a; f='z_'+nm
    if n==1: L=['1 0 0.05 -75 %.3f 0 0 0\n'%(float(rampc(-75))+.4)]
    else: L=['1 0 0.05 %.3f %.3f 0 0 0\n'%(-19.5-8.2*i,float(rampc(-19.5-8.2*i))+.4) for i in range(8)]+['1 0 3.0 0 -50 78 0 0 0\n'.replace('0 -50 78','%.1f -50 78'%0),'1 0 6.0 0 -50 78 0 0 0\n'.replace('6.0 0 -50','6.0 0 -50')]
    L=[' '.join(q.split()) for q in L]
    L=[q if len(q.split())==8 else ' '.join([q.split()[0]]+q.split()[2:]) for q in L]
    open(f+'.txt','w').write('\n'.join(L)+'\n'); subprocess.run(['./balls2','rg_%s.bin'%g,f+'.txt',f+'.bin',str(T),str(tx),str(ty),str(mu),str(c),'.5','2.5e-5',str(ma)]); t,X,_=load(f+'.bin'); os.remove(f+'.bin')
    N=X.shape[1]; up=X[:,:,2]>74; r=[int((np.diff(up[:,i].astype(int))==1).sum()) for i in range(N)]; return nm,n,r[:8 if n>1 else 1],int((X[:,:,2].min(0)<26).sum()),X[-1,:,:3].round(1).tolist()
if __name__=='__main__':
    B=e.body(); S=e.screw(); b=layers(B); b=b[(abs(b[:,:,0]).min(1)<9)&(b[:,:,1].min(1)<-9)&(b[:,:,2].max(1)>26)]; s=layers(S,.2,S.bounding_box()[2])
    G=M.batch_boolean([poly(g,1.) for g in e.guides()],OP)
    A=e.ramp(); print('ball to posts, smallest gap %.2f'%min(M.sphere(4,64).translate([0,float(y),float(rampc(y))]).min_gap(G,5) for y in np.linspace(-30,-13,60)))
    for n,q,z in(('H',(0,0,.3),20),('Lo',(0,0,-.2),20),('Lf',(.05,0,0),20)): write('rg_%s.bin'%n,np.concatenate([b]+[side(m.translate(list(q))) for m in A]),s)
    m=np.concatenate([b]+[side(q) for q in A]); write('rg_S.bin',m,s,-12.); write('rg_F.bin',m,s,-45.)
    P,St=.3,2.104; J=[('lone_d%g'%c,'R15',1,.35,c,P,0,0,13) for c in(.055,.09,.13)]+[('lone_steel','R15',1,.25,.06,St,0,0,13),('lone_uphill1deg','R15',1,.35,.09,P,0,-1,13),('lone_down1deg','R15',1,.35,.05,P,0,1,13),('lone_side','R15',1,.35,.07,P,1,0,13),('lone_high','H',1,.35,.07,P,0,0,13),('lone_high_side','H',1,.35,.07,P,1,0,13),('lone_shift','Lf',1,.35,.07,P,0,0,13),('lone_low','Lo',1,.35,.07,P,0,0,13),('lone_slow','S',1,.35,.07,P,0,0,18),('lone_fast','F',1,.35,.07,P,0,0,9)]
    J+=[('queue','R15',9,.35,.055,P,0,0,32),('queue_steel','R15',9,.25,.04,St,0,0,32),('queue_drag','R15',9,.35,.11,P,0,-1,32),('queue_fast','F',9,.35,.055,P,0,0,16)]
    with Pool(4) as p:
        for r in p.imap(run,J,chunksize=1): print(r[0],'| trips to the top per ball',r[2],'| lost',r[3],'' if all(r[2]) else [r[4][i] for i in range(len(r[2])) if not r[2][i]],flush=True)
