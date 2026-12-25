from rig import *; from layers import layers
import sys
def one(a):
    g,mu,crr,mass,n,tx,ty=a; nm='f_'+'_'.join(str(x) for x in a); fn=nm+'.txt'
    if n==1: open(fn,'w').write('1 0 0.1 -40 %.3f 0 0 0\n'%(feed(-40)+4.3))
    else: balls(fn,n)
    subprocess.run(['./balls2','rg_%s.bin'%g,fn,nm+'.bin','20',str(tx),str(ty),str(mu),str(crr),'.6','2e-5',str(mass)]); t,X,_=load(nm+'.bin'); os.remove(nm+'.bin'); os.remove(fn)
    N=X.shape[1]; top=(X[:,:,2]>ZE+1); out=(X[:,:,1]<-60)&(X[:,:,2]>ZE-8); 
    return a,int((np.diff(top.astype(int),axis=0)==1).sum()),int((np.diff(out.astype(int),axis=0)==1).sum()),int((X[:,:,2].min(0)<26).sum()),X[-1,:,:3].round().tolist()
if __name__=='__main__':
    B=e.body(); V={'u35':dict(up=3.5),'u45':dict(up=4.5)}
    for k,p in V.items():
        m=e.screw(**p); print(k,m.status().name,'bodies',len(m.decompose()),'height %.1f'%(m.bounding_box()[5]-m.bounding_box()[2]),'turn gap base %.2f cap %.2f'%(min(m.rotate([0,0,a]).min_gap(B,3) for a in range(0,360,20)),m.min_gap(e.cap_(),3)),'drop-in from above, best overlap mm3 %.2f'%min(max((m.rotate([0,0,a]).translate([0,0,h])^B).volume() for h in range(0,75,5)) for a in (0,90,180,270)),flush=True)
        write('rg_%s.bin'%k,tri(B),tri(m))
    J=[(k,mu,cr,ma,n,tx,ty) for k in V for n in(1,7) for mu,cr,ma in((.2,.008,2.104),(.35,.02,.3)) for tx,ty in((0,0),(1,0),(0,1),(0,-1))]
    with Pool(4) as p: r=p.map(one,J,chunksize=1)
    for i in range(0,len(r),4): q=r[i:i+4]; print(q[0][0][:5],'reached top',[x[1] for x in q],'left along exit',[x[2] for x in q],'lost',[x[3] for x in q],'| level end',q[0][4][:3])
