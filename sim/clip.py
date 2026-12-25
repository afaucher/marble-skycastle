"""Cut a repeating stretch out of the 10 minute run: the balls must stand where (other) balls stood 15*k s earlier."""
from look import *; from scipy.optimize import linear_sum_assignment as LS
import json,base64
t,X,A=load('L0.bin'); P=X[:,:,:3]; best=[]
def cost(i,j,full=False):
    m=0;o=[]
    for a,b in((0,14),(14,24)):
        D=np.linalg.norm(P[i,a:b,None]-P[j,None,a:b],axis=2); r,c=LS(D**2); m=max(m,D[r,c].max()); o+=(c+a).tolist()
    return m,o
for T in(30,45,60):
    for i in range(3000,50000,50):
        if i+T*100<len(P): best.append((cost(i,i+T*100)[0],T,i))
best.sort(); print(best[:5]); m,T,i=best[0]; i0=i//1; Q=P[i:i+T*100+1:4]; a=A[i:i+T*100+1:4]; print('gap at the join %.1f mm'%m,'frames',len(Q))
json.dump(dict(t0=round(float(t[i]),3)%15,T=T,dt=.04,n=24,red=14,p=base64.b64encode(np.round(Q*50).astype('<i2').tobytes()).decode(),a=base64.b64encode(np.round(a*1e4).astype('<i2').tobytes()).decode()),open('clip.json','w')); import os; print(os.path.getsize('clip.json')/1e6,'MB')
