"""Everything a ball can touch, as triangle meshes, one per rigid body, for sim/balls.cpp. Units mm, g, s."""
import json,base64,struct,sys
from envelope import load,group
from style import *
from stairarm import arm,props
P=json.load(open('../style/castle.json'))['parts']; B=[]
def tri(v,f): return np.asarray(v,float)[np.asarray(f,int)]
st=[tri(np.frombuffer(base64.b64decode(p['v']),'<i2').reshape(-1,3)/100.,np.frombuffer(base64.b64decode(p['f']),'<u4').reshape(-1,3)) for p in P if p['n'] not in('trees','dowels','cramps')]
G=load(); W={}; PI={}; per=6/144.; balls=[]; other={}
for g in G:
    o=g['o']; f=np.array(o['i'] or np.arange(len(g['v']))).reshape(-1,3); v=g['v']; w=v@g['R'][0].T+g['t'][0]
    if not g['mov']: 
        if o['k']=='steel' and w[:,2].min()>0 : st.append(tri(w,f))
        continue
    n=group(o,g['W0'])
    if o['k'] in('ba','bb') and np.ptp(g['t'],axis=0).max()>14: balls.append((o['k'],w.min(0)/2+w.max(0)/2,(g['t'][1]-g['t'][0])/per)); continue
    if n in('lift wheels','screw','lift gears'):
        i=9 if n=='screw' else int(np.argmin(abs(np.array([44,104,164])-(w[:,2].min()+w[:,2].max())/2))); R=g['R']/np.linalg.norm(g['R'][0],axis=0); d=R[1]@R[0].T; q=np.array([d[2,1]-d[1,2],d[0,2]-d[2,0],d[1,0]-d[0,1]]); a=np.arcsin(np.linalg.norm(q)/2)/per; W.setdefault(i,[]).append(tri(w,f)); other[i]=q/np.linalg.norm(q)*a
    if n=='pistons':
        z=g['t']; u=np.array([-np.sin(np.radians(22)),0,np.cos(np.radians(22))]); s=(z-z[0])@u; T=np.arange(144)*per; A=np.c_[np.cos(2*np.pi*T),np.sin(2*np.pi*T),np.ones(144)]; c,r,_,_=np.linalg.lstsq(A,s,rcond=None); c0=(w.min(0)+w.max(0))/2; assert abs(A@c-s).max()<.02,abs(A@c-s).max()
        key=int(round((((c0-(-78,-57,11.2))@[np.cos(np.radians(22)),0,np.sin(np.radians(22))]))/9)); PI.setdefault(key,[]).append((tri(w+u*c[2],f),c[:2]))
out=open('../sim/geo.bin','wb'); n=0
def put(ty,par,T): 
    global n; n+=1; T=T[np.linalg.norm(np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]),axis=1)>1e-9]; par=(list(map(float,par))+[0]*16)[:16]; out.write(struct.pack('<ii16d',ty,len(T),*par)); out.write(T.astype('<f8').tobytes()); print(n-1,ty,len(T),np.round(par[:12],3).tolist(),T.reshape(-1,3).min(0).round(1).tolist(),T.reshape(-1,3).max(0).round(1).tolist())
put(0,[],np.concatenate(st))
for i in(0,1,2): w=other[i]; put(1,[-72,0,[44,104,164][i],*w],np.concatenate(W[i]))
put(1,[0,0,0,*other[9]],np.concatenate(W[9]))
for i in range(4):
    s=1 if i%2==0 else -1; m=arm(i>0,6.5); m=m if s>0 else m.mirror((1,0,0)); M_,C,J,_=props(arm(i>0,6.5),6.5); I=J[1,1]+M_*(C[0]**2+C[2]**2); t=tm(m); x=64. if s>0 else 100.; piv=[x,0,181.-31*i]
    put(3,[*piv,0,s,0,M_,C[0]*s,C[1],C[2],I,300.,np.radians(4),np.radians(23)],tri(t.vertices+piv,t.faces))
u=[-np.sin(np.radians(22)),0,np.cos(np.radians(22))]
for k in sorted(PI): c=PI[k][0][1]; assert all(abs(x[1]-c).max()<.03 for x in PI[k]); put(2,[0,0,0,*u,c[0],c[1],2*np.pi],np.concatenate([x[0] for x in PI[k]]))
out.close(); json.dump([[k,*p.tolist(),*v.tolist()] for k,p,v in balls],open('../sim/start.json','w')); print('balls',[(k,p.round(1).tolist(),v.round().tolist()) for k,p,v in balls])
