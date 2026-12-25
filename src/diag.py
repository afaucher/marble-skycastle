import numpy as np, sys
from sim import run
T=float(sys.argv[1]) if len(sys.argv)>1 else 24
def go(kw):
    o,v=run(T,quiet=True,**kw); P=o['pos']; nA=v['nA']; L=[str(kw)]
    L.append('lost %s'%o['lost'][:6])
    L.append('torque '+' '.join('%s %.2f/%.1f'%(n,abs(o['tq'][60:,i].mean())/1e6,o['pk'][60:,i].max()/1e6) for i,n in enumerate(o['names'])))
    for i in [0,1,5,18,nA,nA+1,nA+3]: L.append(str(i)+' '+' '.join('%d,%d,%d'%tuple(P[f,i].round()) for f in range(0,len(P),45)))
    return '\n'.join(L)
if __name__=='__main__':
    from multiprocessing import Pool
    ks=[{}, dict(mu=.15), dict(mu=.35)]
    with Pool(3) as p:
        for s in p.imap(go,ks): print(s,'\n',flush=True)
