import numpy as np,struct,sys
sys.path.insert(0,'../src')
TK=dict(np.load('/home/user/marble/out/tracks2.npz')); LB=[];LP=[]
for k,c in TK.items(): LP+=list(c); LB+=[(k,i/len(c)) for i in range(len(c))]
for z in np.arange(32,152,2): LP.append((0,-13,z)); LB.append(('screw',(z-32)/120))
for i,z0 in enumerate((44,104,164)):
    for a in np.arange(0,360,6): x=-72+30*np.cos(np.radians(a)); 
    for a in np.arange(-90,91,5): s=1 if i%2==0 else -1; LP.append((-72+s*30*np.cos(np.radians(a)),0,z0+30*np.sin(np.radians(a)))); LB.append(('wheel%d'%(i+1),(a+90)/180))
c22=np.cos(np.radians(22)); s22=np.sin(np.radians(22))
for u in np.arange(-6,196,3): q=u; LP.append((-78+c22*q-s22*22.5,-57,11.2+s22*q+c22*22.5+4)); LB.append(('steps',(u+6)/202))
for u in np.arange(0,1.01,.05): LP.append((64+36*u,0,140)); LB.append(('arms',u))
for u in np.linspace(0,1,30): LP.append((104-53*u,0,64-9*u)); LB.append(('ret',0.))
LP=np.array(LP); from scipy.spatial import cKDTree; TR=cKDTree(LP)
def load(f): b=open(f,'rb').read(); n,a,_=struct.unpack('3i',b[:12]); r=np.frombuffer(b[12:],'f4'); r=r[:len(r)//(1+4*n+a)*(1+4*n+a)].reshape(-1,1+4*n+a); return r[:,0],r[:,1:1+4*n].reshape(-1,n,4),r[:,1+4*n:]
def where(p):
    if 48<p[0]<116 and abs(p[1])<9 and 60<p[2]<200 and not p[2]<62: return 'arms',(190-p[2])/130,0.
    d,i=TR.query(p[:3]); return (*LB[i],d)
if __name__=='__main__':
    t,X,A=load(sys.argv[1]); 
    for i in range(X.shape[1]):
        w=[where(p) for p in X[::25,i,:3]]; o=[]; 
        for k,(n,f,d) in enumerate(w):
            if d>14 : n='OFF'
            if not o or o[-1][0]!=n: o.append([n,t[k*25],X[k*25,i,:3].round().tolist()])
        p=X[-1,i,:3]; v=np.linalg.norm(X[-1,i,:3]-X[-100,i,:3]); print(i,' '.join('%s@%.1f'%(a,b) for a,b,_ in o),'| end',p.round(1).tolist(),'moved in last s %.1f'%v,'peak N %.1f'%X[:,i,3].max(), [q for q in o if q[0]=='OFF'][:1])
