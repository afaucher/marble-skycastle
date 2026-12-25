import subprocess; from sweep import *
def g(a):
    n,arg=a; subprocess.run(['./balls','geo_final.bin']+arg); return n
J=[('more',['b1.txt','x1.bin','60','0','0','.25','.01','.6']),('more_tilt',['b1.txt','x2.bin','60','-.7','.7','.3','.015','.6']),('fine step',['b0.txt','x3.bin','25','0','0','.25','.01','.6','2e-5']),('fine step tilt',['b0.txt','x4.bin','25','1','0','.35','.02','.6','2e-5'])]
with Pool(4) as p: p.map(g,J)
import sweep
for n,a in J:
    t,X,A=load(a[1]); k=X.shape[1]; lost=[(i,X[-1,i,:3].round().tolist()) for i in range(k) if X[:,i,2].min()<16]; z=np.ptp(X[-1200:,:,:3],axis=0).max(1); print(n,k,'balls lost',lost,'still for 12 s',[(i,X[-1,i,:3].round().tolist()) for i in np.where(z<2)[0]],'peak N %.1f'%X[:,:,3].max())
