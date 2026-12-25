import sys,struct,numpy as np,trimesh
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from look import load,TK
def geo(fn='geo.bin'):
    b=open(fn,'rb').read(); i=0; o=[]
    while i<len(b): ty,n=struct.unpack('<ii',b[i:i+8]); p=np.frombuffer(b[i+8:i+136],'<f8'); o.append((ty,p,np.frombuffer(b[i+136:i+136+72*n],'<f8').reshape(-1,3,3))); i+=136+72*n
    return o
B=geo()
def pose(j,t,ang=None):
    ty,p,T=B[j]
    if ty==2: return T+p[3:6]*(p[6]*np.cos(p[8]*t)+p[7]*np.sin(p[8]*t))
    if ty in(1,3):
        w=np.linalg.norm(p[3:6]); a=w*t if ty==1 else ang; R=trimesh.transformations.rotation_matrix(a,p[3:6]/w)[:3,:3]; return (T-p[:3])@R.T+p[:3]
    return T
def cut(T,ax,c):
    d=T[:,:,ax]-c; m=(d.min(1)<0)&(d.max(1)>=0); S=[]
    for q,e in zip(T[m],d[m]):
        s=[]
        for i in range(3):
            j=(i+1)%3
            if (e[i]<0)!=(e[j]<0): s.append(q[i]+(q[j]-q[i])*(e[i]/(e[i]-e[j])))
        if len(s)==2: S.append(s)
    return np.array(S)
def draw(a,ax,c,win,t,balls,js=None,path=None):
    u,v=[i for i in range(3) if i!=ax]; 
    from matplotlib.collections import LineCollection as LC
    for j in range(len(B)):
        T=pose(j,t,.07) ; lo,hi=T.reshape(-1,3).min(0),T.reshape(-1,3).max(0)
        if j==0: m=np.all([(T[:,:,i].max(1)>w0-9)&(T[:,:,i].min(1)<w1+9) for i,(w0,w1) in((u,win[:2]),(v,win[2:]))],0); T=T[m]
        S=cut(T,ax,c)
        if len(S): a.add_collection(LC(S[:,:,[u,v]],colors='k' if j==0 else 'C%d'%(j%9+0) ,lw=1.2 if j==0 else .9))
    for p in balls:
        if abs(p[ax]-c)<4: a.add_patch(plt.Circle((p[u],p[v]),np.sqrt(16-(p[ax]-c)**2),fc='#c0d8ff',ec='b',alpha=.6))
    for k,q in TK.items():
        m=abs(q[:,ax]-c)<4; a.plot(np.where(m,q[:,u],np.nan),np.where(m,q[:,v],np.nan),'r:',lw=.8)
    a.set_xlim(win[0],win[1]); a.set_ylim(win[2],win[3]); a.set_aspect('equal'); a.grid(alpha=.3); a.set_title('%s=%.1f t=%.2f'%('xyz'[ax],c,t),fontsize=8)
