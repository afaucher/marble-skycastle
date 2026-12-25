import split; from style import *
d=split.load(('trees','tray','lid'),extra=True); k=d['cramps']; p=d['dowels']; f=d['forks']
print('pins',len(p.decompose()),'keys',len(k.decompose()),'| pin-key overlap mm3 %.3f'%(k^p).volume(),'fork-key %.3f fork-pin %.3f'%((k^f).volume(),(p^f).volume()),'| closest pin to key %.2f mm'%min([a.min_gap(b,5.) for a in k.decompose() for b in p.decompose()]),'closest pins %.2f'%min([a.min_gap(b,9.) for i,a in enumerate(p.decompose()) for b in p.decompose()[:i]]))
