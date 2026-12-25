"""Extra ball runs on the exact printed meshes. NOTE: wheel 1 turns at a prescribed speed here; gear teeth drive wheel 2. The crank test is wheel_crank.py."""
import subprocess,sys,os,numpy as np; from multiprocessing import Pool
def load(f):
    b=open(f,'rb').read(); N,na,_=np.frombuffer(b,'<i4',3); r=np.frombuffer(b,'<f4',offset=12).reshape(-1,1+4*N+na); return r[:,0],r[:,1:1+4*N].reshape(len(r),N,4),r[:,1+4*N:]
def go(a):
    n,geo,mass,crr,tx,ty,gap,N,T=a; q='wh_%s.txt'%n; f='wh_%s.bin'%n
    open(q,'w').write('\n'.join('1 %.2f %.2f 0 %.2f 0 0 0'%(k*gap,-2.,44.5+.14*33+.3) for k in range(N))+'\n')
    e=subprocess.run(['./balls3',geo,q,f,str(T),str(tx),str(ty),'.25',str(crr),'.6','4e-5' if mass>1 else '1e-5',str(mass)],stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,env=dict(os.environ,GLOG='1')).stderr; return a,f,e
def rep(a,f,e):
    t,X,A=load(f); c=dict(fed=0,on_wheel1=0,handed=0,out=0,lost=0); why=[]
    for i in range(X.shape[1]):
        if a[6]*i>t[-1]: continue
        p=X[int(a[6]*i/.01)+2:,i,:3]; tt=t[int(a[6]*i/.01)+2:]; r1=np.hypot(p[:,0]+72,p[:,2]-44); r2=np.hypot(p[:,0]+72,p[:,2]-104); on=np.where((r1<30.8)&(p[:,2]>50))[0]; h=np.where((r2<30.8)&(p[:,2]>82)&(p[:,0]<-72))[0]; o=np.where((p[:,0]>-25)&(p[:,2]>115))[0]
        c['fed']+=1; c['on_wheel1']+=len(on)>0; c['handed']+=len(h)>0; c['out']+=len(o)>0; end=p[o[0]] if len(o) else p[-1]
        if not len(o): why.append((i,end.round(1).tolist()))
        c['lost']+=(not len(o)) and (abs(end[1])>6.5 or end[2]<9)
    g=np.array([l.split() for l in e.decode().split('\n') if l],float); s=''
    if len(g): k=g[:,0]>1; u=np.degrees(g[k,1]+g[k,2]); s='wheel 2 lag %.2f..%.2f deg, tooth force up to %.3f N'%(u.min(),u.max(),g[k,3].max())
    return c,why[:5],s,'ball force max %.2f N'%X[:,:,3].max()
if __name__=='__main__':
    J=[('level_gear','wh.bin',2.1,.055,0,0,1.8,8,34),('xp','wh.bin',2.1,.055,1,0,1.8,8,34),('xm','wh.bin',2.1,.055,-1,0,1.8,8,34),('yp','wh.bin',2.1,.055,0,1,1.8,8,34),('ym','wh.bin',2.1,.055,0,-1,1.8,8,34),('pla','wh.bin',.33,.055,0,0,1.8,8,34),('crowd','wh.bin',2.1,.055,0,0,1.6,14,42),('fast','whf.bin',2.1,.055,0,0,.95,14,24)]
    if len(sys.argv)>1: J=[j for j in J if j[0] in sys.argv[1:]]
    with Pool(2) as P:
        for r in P.imap(go,J): print(r[0][0],*rep(*r),flush=True)
