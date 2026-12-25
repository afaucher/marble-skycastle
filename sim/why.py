import sect; from rig1 import *; from sect import geo,cut
import matplotlib.pyplot as plt; from matplotlib.collections import LineCollection as LC
open('q.txt','w').write('1 0 0 -24 %.3f 0 0 0\n'%(feed(-24)+4.3)); subprocess.run(['./balls2','rg_smooth.bin','q.txt','q.bin','14','0','0','.35','.02','.6','2e-5','.3']); t,X,_=load('q.bin'); P=X[:,0]
for k in range(0,1400,25): print(t[k],P[k,:3].round(2).tolist(),'N %.4f'%P[k,3],end=' ; ' if k%100 else '\n')
G=geo('rg_smooth.bin'); f,a=plt.subplots(1,4,figsize=(22,7))
def rot(T,t): w=-20*2*np.pi/60*t; c,s=np.cos(w),np.sin(w); return T@np.array([[c,-s,0],[s,c,0],[0,0,1]]).T
def dr(ax,ti,axi,c,win):
    u,v=[i for i in range(3) if i!=axi]
    for T,co in((G[0][2],'k'),(rot(G[1][2],ti),'tab:purple')):
        s=cut(T,axi,c)
        if len(s): ax.add_collection(LC(s[:,:,[u,v]],colors=co))
    p=P[int(ti*100)]; h=16-(p[axi]-c)**2
    if h>0: ax.add_patch(plt.Circle((p[u],p[v]),h**.5,fc='#c0d8ff',ec='b',alpha=.6))
    ax.set_xlim(*win[:2]); ax.set_ylim(*win[2:]); ax.set_aspect('equal'); ax.grid(alpha=.3); ax.set_title('t=%.2f %s=%.1f'%(ti,'xyz'[axi],c))
dr(a[0],10.,0,0.,(-35,-5,24,50)); dr(a[1],11.,0,0.,(-35,-5,24,50)); dr(a[2],10.,2,float(P[1000,2]),(-18,18,-30,6)); dr(a[3],11.5,2,float(P[1000,2]),(-18,18,-30,6)); plt.tight_layout(); plt.savefig('why.png',dpi=65)
