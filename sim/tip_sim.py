import subprocess,sys,numpy as np; from multiprocessing import Pool; from look import load
def go(a):
    n,mass,crr,tx,ty,gap=a; q='t_%s.txt'%n; N=6
    open(q,'w').write('\n'.join('1 %.2f %.2f 0 %.2f 0 0 0'%(k*gap,25.6,190.4) for k in range(N))+'\n'); f='t_%s.bin'%n
    subprocess.run(['./balls2','tip.bin',q,f,str(N*gap+3),str(tx),str(ty),'.25',str(crr),'.6','4e-5' if mass>1 else '1e-5',str(mass)],stdout=subprocess.DEVNULL); return a,f
def rep(a,f):
    t,X,A=load(f); r=[]
    for i in range(X.shape[1]):
        p=X[:,i,:3]; k0=int(a[5]*i/.01)+2; p=p[k0:]; tt=t[k0:]
        a1=np.where((p[:,0]>52)&(p[:,2]>165))[0]; a2=np.where((p[:,0]>74)&(p[:,2]<158)&(p[:,2]>143))[0]; b=np.where((p[:,0]<90)&(p[:,2]<134.5))[0]; off=(abs(p[:,1])>5.5)&(p[:,2]>140)
        r.append('feed%s a1%s a2%s tray%s%s'%('+' if len(a1) else '-','+' if (len(a1) and p[a1[-1],0]>85) else '-','+' if len(a2) else '-','+' if len(b) else '-',' OFF' if off.any() else '')+(' %.2fs'%(tt[b[0]]-tt[a1[0]]) if len(b) and len(a1) else ' end %s'%p[-1].round().astype(int).tolist()))
    good=sum('a1+ a2+ tray+' in x and 'OFF' not in x for x in r); return good,r,np.degrees([A.min(0),A.max(0)]).round(1).tolist()
if __name__=='__main__':
    J=[('steel',2.1,.01,0,0,2.),('steel_drag',2.1,.055,0,0,2.),('steel_xp',2.1,.03,1,0,2.),('steel_xm',2.1,.03,-1,0,2.),('steel_yp',2.1,.03,0,1,2.),('steel_fast',2.1,.03,0,0,.8),('pla',.33,.055,0,0,2.)]
    with Pool(4) as P:
        for a,f in P.imap(go,J): g,r,an=rep(a,f); print(a[0],g,'of 6',an,sorted(set(r))[:4],flush=True)
