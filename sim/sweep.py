import subprocess,sys,json,os; from multiprocessing import Pool
from look import *
def metrics(f,verbose=0):
    t,X,A=load(f); n=X.shape[1]; o=dict(lost=[],stuck=[],laps=[],vmax=0,jam=[])
    V=np.linalg.norm(np.diff(X[:,:,:3],axis=0),axis=2)/.01; V[V>3000]=0; o['vmax']=int(V.max())
    for i in range(n):
        p=X[:,i,:3]; w=[where(q) for q in p[::10]]; d=np.array([q[2] for q in w]); bad=d>14; run=0
        for k,b in enumerate(bad):
            run=run+1 if b else 0
            if run>=8 or p[k*10,2]<16: j=max(0,(k-run)*10); o['lost'].append((i,round(float(t[j]),1),p[j].round().astype(int).tolist())); break
        else:
            z=p[-1000:]; 
            if len(p)>1000 and np.ptp(z,axis=0).max()<3: o['stuck'].append((i,z[-1].round().astype(int).tolist()))
        # laps: passes of a gate at the top of each loop
        red=i<14; g=(p[:,0]>45)&(p[:,2]>170) if red else (p[:,2]>149)&(abs(p[:,0])<8)&(p[:,1]<-18); ks=np.where(np.diff(g.astype(int))==1)[0]; ks=[k for a,k in enumerate(ks) if a==0 or k-ks[a-1]>300]; o['laps'].append(len(ks))
        k=int(X[:,i,3].argmax()); 
        if X[k,i,3]>3: o['jam'].append((i,round(float(t[k]),1),round(float(X[k,i,3]),1),p[k].round().astype(int).tolist()))
    return o
def go(a):
    name,T,tx,ty,mu,crr,geo,start=a; f='w_%s.bin'%name; subprocess.run(['./balls',geo,start,f,str(T),str(tx),str(ty),str(mu),str(crr),'.6']); m=metrics(f); os.remove(f); return a,m
def show(J):
    ok=0
    with Pool(2) as p:
        for a,m in p.imap_unordered(go,J): L=m['laps']; good=not m['lost'] and not m['stuck']; ok+=good; print('OK ' if good else 'BAD',a[0],'tilt',a[2:4],'mu',a[4],'roll',a[5],'red laps',sum(L[:14]),'blue',sum(L[14:]),'vmax',m['vmax'],'| lost',m['lost'][:5],len(m['lost']),'| stuck',m['stuck'][:4],len(m['stuck']),'| jam',m['jam'][:3],flush=True)
    print(ok,'of',len(J),'clean')
if __name__=='__main__':
    T=float(sys.argv[2]) if len(sys.argv)>2 else 60; J=[]
    S=dict(tilt=[(0,0,.25,.01),(1,0,.25,.01),(-1,0,.25,.01),(0,1,.25,.01),(0,-1,.25,.01)],fric=[(0,0,.12,.01),(0,0,.4,.01),(0,0,.25,.003),(0,0,.25,.025)],
      cross=[(tx,ty,mu,c) for tx,ty in((1,0),(-1,0),(0,1),(0,-1)) for mu,c in((.15,.004),(.35,.02))],diag=[(a,b,.25,.01) for a in(-.7,.7) for b in(-.7,.7)])
    for s in sys.argv[1].split(','): J+=[('%s%d'%(s,i),T,*q,'geo.bin','b0.txt') for i,q in enumerate(S[s])]
    show(J)
