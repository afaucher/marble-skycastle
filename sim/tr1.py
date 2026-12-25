from rig import *
def f(a):
    g,n,mu,cr,ma=a; q='q%s%d.txt'%(g,n); 
    if n==1: open(q,'w').write('1 0 0.1 -40 %.3f 0 0 0\n'%(feed(-40)+4.3))
    else: balls(q,n)
    subprocess.run(['./balls2','rg_%s.bin'%g,q,q+'.bin','24','0','0',str(mu),str(cr),'.6','2e-5',str(ma)]); return a,load(q+'.bin')
with Pool(3) as p: R_=p.map(f,[('both@20',1,.35,.02,.3),('both@20',7,.25,.01,2.104),('printed@20',7,.35,.02,.3)])
t,X,_=R_[0][1]
print([(round(float(t[k]),1),X[k,0,:3].round(1).tolist()) for k in range(0,2400,50)])
print('exit height',ZE,'track end z',exitz(-77)+4,feed(-84)+4)
for a,(t,X,_) in R_[1:]: print(a,'end',X[-1,:,:3].round().tolist())
