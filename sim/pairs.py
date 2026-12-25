"""Stress: two balls released onto the top tipping arm almost together, many spacings and tilts. Counts balls thrown out."""
import sys,subprocess,numpy as np; from multiprocessing import Pool; from look import *
G=sys.argv[1]; T='9'
base=[l for l in open('b0.txt')]
def go(a):
    n,dt,tx,ty,mu=a; f='/tmp/pp_%s_%d'%(G.split('.')[0],n)
    # an extra ball dt mm behind the first one on the high bridge
    L=base+['0 0.0 -18.9 -3.0 187.2 0 0 0\n','0 0.0 %.2f -3.6 188.4 0 0 0\n'%(-18.9-dt)]; open(f+'.txt','w').write(''.join(L))
    subprocess.run(['./balls',G,f+'.txt',f+'.bin',T,str(tx),str(ty),str(mu),'.01','.6'],stdout=subprocess.DEVNULL); t,X,A=load(f+'.bin'); k=X.shape[1]
    r=[]
    for i in range(k):
        b=np.where(X[:,i,2]<16)[0]
        if len(b): q=X[max(0,b[0]-12),i,:3].round().tolist(); r.append((i,q))
    return a,r
if __name__=='__main__':
    print(''.join(base[:3]),len(base)); J=[(n,8.1+(n%8)*1.7,*[(0,0),(1,0),(-1,0),(0,1)][n//8%4],(.25,.15,.35)[n%3]) for n in range(int(sys.argv[2]))]
    bad=0
    with Pool(4) as p:
        for a,r in p.imap(go,J): bad+=bool(r); r and print(a,r)
    print(G,'runs',len(J),'with a ball thrown out',bad)
