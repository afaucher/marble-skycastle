import sys; from sim import run; import numpy as np
from multiprocessing import Pool
def go(kw):
    T=kw.pop('T',16); o,v=run(T,quiet=True,**kw); P=o['pos']; nA=v['nA']; n=['U1','D1','CAM','SCREW']; s=[str(kw),'lost %s'%o['lost'][:5]]
    for k in range(0,len(P),30*max(2,T//8)): s.append('t%2d A '%(k//30)+' '.join('%d,%d,%d'%tuple(P[k,i].round()) for i in (0,1,3,8,15,16,17,20,29))+' | B '+' '.join('%d,%d,%d'%tuple(P[k,i].round()) for i in (nA,nA+1,nA+2,nA+5))+' | tq '+' '.join('%.1f'%(x/1e6) for x in o['pk'][k]))
    return '\n'.join(s)
if __name__=='__main__':
    ks=eval(sys.argv[1]) if len(sys.argv)>1 else [{},dict(mu=.15),dict(mu=.35)]
    with Pool(4) as p:
        for s in p.imap(go,ks): print(s,'\n',flush=True)
