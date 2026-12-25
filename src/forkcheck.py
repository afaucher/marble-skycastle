import split; from style import *
f=split.load(('trees','tray','lid'),extra=True)['forks']; b=split.cut(add(list(split.load(('trees','tray','lid')).values())),'back'); print('fork leaves back towards -y, overlap mm3 at each step:',[round((f.translate([0,-d,0])^b).volume(),2) for d in(0,.5,1,2,4,7,10,14,20,30)])
d=split.load(('trees','tray','lid')); cr=split.load(('trees','tray','lid'),extra=True); A_=add(list(d.values())); print('keys in stone overlap %.3f, dowels in stone overlap %.3f'%((cr['cramps']^A_).volume(),(cr['dowels']^A_).volume()))
