# where does a road lack its handrail? checks both sides of every road each 1.5 mm against the finished stone and moving parts
import json,base64
from style import *
T=dict(np.load('../out/tracks2.npz')); P=json.load(open('../style/castle.json'))['parts']; S=[]
import trimesh
from collections import defaultdict
G=[]
for p in P:
    if p['m']=='leaf': continue
    v=np.frombuffer(base64.b64decode(p['v']),'<i2').reshape(-1,3)/100.; f=np.frombuffer(base64.b64decode(p['f']),'<u4').reshape(-1,3); G.append((p['n'],M(Mesh(v.astype('f4'),f.astype('u4')))))
for k,c in T.items():
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c[:,:2],axis=0),axis=1))]; t=np.gradient(c[:,:2],axis=0); t/=np.linalg.norm(t,axis=1)[:,None]; Q=np.arange(.8,s[-1],1.5)
    for sd in(-1,1):
        X=[]
        for q in Q: j=min(np.searchsorted(s,q),len(s)-1); X.append((c[j,0]-t[j,1]*5.5*sd,c[j,1]+t[j,0]*5.5*sd,c[j,2]))
        cov=np.zeros(len(Q))
        for par in(0,1):
            tst=add([M.cylinder(3.4,.3,.3,6).translate([float(x),float(y),float(z-.6)]) for x,y,z in X[par::2]])
            for n,g in G:
                for q in (tst^g).decompose():
                    b=q.bounding_box(); h_=b[5]-b[2]; m=((b[0]+b[3])/2,(b[1]+b[4])/2,b[5]); i=min(range(par,len(X),2),key=lambda i:np.hypot(X[i][0]-m[0],X[i][1]-m[1])+(0 if -1<m[2]-X[i][2]<3.2 else 99)); cov[i]=max(cov[i],h_)
        bad=cov<.6; i=0
        while i<len(Q):
            if bad[i]:
                j=i
                while j+1<len(Q) and bad[j+1]: j+=1
                if j-i>=1: print(k,'side',sd,'s %.0f-%.0f of %.0f'%(Q[i],Q[j],s[-1]),'at',np.round(X[(i+j)//2]).tolist())
                i=j
            i+=1
