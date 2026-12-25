import numpy as np,struct,subprocess
def geo(fn,T): 
    T=np.array(T,float); open(fn,'wb').write(struct.pack('<ii16d',0,len(T),*[0]*16)+T.astype('<f8').tobytes())
q=[(-300,-50,0),(300,-50,0),(300,50,0),(-300,50,0)]; geo('vp.bin',[[q[0],q[1],q[2]],[q[0],q[2],q[3]]])
def run(ball,T,tx,mu,crr,e,g='vp.bin',dt=4e-5):
    open('vb.txt','w').write(ball); subprocess.run(['./balls',g,'vb.txt','vo.bin',str(T),str(tx),'0',str(mu),str(crr),str(e),str(dt)]); b=open('vo.bin','rb').read(); n,a,_=struct.unpack('3i',b[:12]); return np.frombuffer(b[12:],'f4').reshape(-1,1+4*n+a)
g=9810
for tx,mu,crr in((3,.25,0),(3,.25,.01),(60,.1,0)):
    r=run('0 0 -200 0 4 0 0 0',.25 if tx>30 else .4,tx,mu,crr,.6); t=r[-1,0]; a=2*(r[-1,1]+200)/t**2; s,c=np.sin(np.radians(tx)),np.cos(np.radians(tx)); th=g*(s-mu*c) if tx>30 else 5/7*g*(s-crr*c); print('slope',tx,'friction',mu,'rolling res',crr,'acceleration sim %.1f theory %.1f'%(a,th))
r=run('0 0 0 0 54 0 0 0',.6,0,.25,.01,.6); z=r[:,3]; i=np.argmin(z[:15]); print('drop 50 mm rebound sim %.2f theory %.2f'%(z[i:].max()-4,50*.36))
# V groove, two rods' worth of slope: rolling on two lines
h=.8; V=[]
for s in(-1,1): a,b,c_,d=(-300,0,0),(300,0,0),(300,s*20,20),(-300,s*20,20); V+=[[a,b,c_],[a,c_,d]]
geo('vv.bin',V); r=run('0 0 -200 0 %.4f 0 0 0'%(4*2**.5),.4,3,.25,0,.6,'vv.bin'); a=2*(r[-1,1]+200)/r[-1,0]**2; re=4/2**.5; print('90 deg groove sim %.1f theory %.1f'%(a,g*np.sin(np.radians(3))/(1+.4*16/re**2)))
