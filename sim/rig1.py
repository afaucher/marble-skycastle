"""One ball at a time, let go from rest at different places on the feed track of the printed rig."""
from rig import *; from layers import layers
def one(a):
    g,mu,crr,mass,y,tx,ty=a; nm='%s_%g_%g_%g_%g_%g'%(g,mu,crr,mass,y,tx+3*ty); open('rb_%s.txt'%nm,'w').write('1 0 0.1 %.3f %.3f 0 0 0\n'%(y,feed(y)+4.3)); subprocess.run(['./balls2','rg_%s.bin'%g,'rb_%s.txt'%nm,'ro_%s.bin'%nm,'12',str(tx),str(ty),str(mu),str(crr),'.6','2e-5',str(mass)]); t,X,_=load('ro_%s.bin'%nm); os.remove('ro_%s.bin'%nm); os.remove('rb_%s.txt'%nm)
    return a,X[:,0,2].max()>50,X[-1,0,:3].round(1).tolist(),np.ptp(X[-200:,0,:3],axis=0).max()<.3
if __name__=='__main__':
    B=e.body(); S=e.screw(); K=box(-9,9,-95,-13,24,110)
    b=layers(B); c=b.reshape(-1,3,3); m=(c[:,:,0].min(1)<9)&(c[:,:,0].max(1)>-9)&(c[:,:,1].min(1)<-9)&(c[:,:,2].max(1)>26); b=b[m]; s=layers(S,.2,S.bounding_box()[2]); print('triangles',len(b),len(s)); write('rg_layer.bin',b,s); write('rg_smooth.bin',tri(B),tri(S))
    ms,mp=2.104,.3; Y=(-18,-24,-31.3,-40,-52.7,-65); J=[(g,mu,cr,ma,y,0,0) for g in('smooth','layer') for mu,cr,ma in((.25,.01,ms),(.35,.02,mp),(.35,.04,mp)) for y in Y]
    with Pool(4) as p: r=p.map(one,J,chunksize=1)
    for k in range(0,len(J),len(Y)): print(J[k][0],'friction',J[k][1],'roll',J[k][2],'g',J[k][3],'| lifted %d of %d'%(sum(x[1] for x in r[k:k+len(Y)]),len(Y)),'| stopped at y:',[x[2][1] for x in r[k:k+len(Y)] if not x[1]])
