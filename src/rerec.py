import json,numpy as np,test_tip as tt
import stairarm_sim as ss
from stairarm import arm,props
from arch import TU
cx=6.5; ss.PR.update({(cx,b):props(arm(b,cx),cx) for b in(0,1)})
p=dict(cw=2.1,cx=cx,rest=4,tip=32,L=27,damp=300,mu=.25,dt=2*TU,feed=1,zf=1.5,v=180); r,F,tin,tout=tt.run(p,T=17,n=9,log=True); i=6
t=np.array([f[0] for f in F]); a,b=next(f[0] for f in F if f[0]>tin[i] and f[1][i][0]>tt.XL-12.5),tout[i]; m=(t>=a)&(t<=b); s=(t>=a)&(t<=a+2*TU+.02)
print(r['out'],r['fell'],r['transit'],'dur',b-a,'angle range',np.degrees(np.array([f[2] for f in F]).min(0)),np.degrees(np.array([f[2] for f in F]).max(0)))
R=json.load(open('../out/rec_old.json')); print('old dur',R['tip']['dur'])
R['tip']=dict(dur=b-a,p=[[round(x-a,3),*np.round(f[1][i],2).tolist()] for x,f in zip(t[m][::2],[F[j] for j in np.where(m)[0][::2]])],ang=[[round(x-a,3),*np.round(F[j][2],3).tolist()] for x,j in zip(t[s][::2],np.where(s)[0][::2])])
json.dump(R,open('../out/rec.json','w'))
