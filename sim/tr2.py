from rig import *
def f(a):
    g,mu,cr,ma=a; q='qq%s_%g.txt'%(g,mu); open(q,'w').write('1 0 0.1 -40 %.3f 0 0 0\n'%(feed(-40)+4.3)); subprocess.run(['./balls2','rg_%s.bin'%g,q,q+'.bin','24','0','0',str(mu),str(cr),'.6','2e-5',str(ma)]); return a,load(q+'.bin')
S={'up1.5':dict(up=1.5),'up2.5':dict(up=2.5),'up3.5':dict(up=3.5)}; B=e.body()
for k,p in S.items(): m=e.screw(**p); print(k,m.status().name,len(m.decompose()),'gap to base %.2f'%min(m.rotate([0,0,a]).min_gap(B,3) for a in range(0,360,15)),'hits cap %.2f'%(m^e.cap_()).volume()); write('rg_%s.bin'%k,tri(B),tri(m))
with Pool(4) as p: R_=p.map(f,[(k,mu,cr,ma) for k in S for mu,cr,ma in((.2,.008,2.104),(.4,.03,.3))],chunksize=1)
for a,(t,X,_) in R_:
    x=X[:,0]; out=(x[:,1]<-60)&(x[:,2]>ZE-6); n=int(np.sum(np.diff(out.astype(int))==1)); print(a,'came out at the top',n,'times; end',x[-1,:3].round(1).tolist(),'| near top:',[(round(float(t[k]),2),x[k,:3].round(1).tolist()) for k in np.where(x[:,2]>ZE-1)[0][::25]][:8],'peak N %.2f'%x[:,3].max())
