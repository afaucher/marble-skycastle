# stone that meets stone at the two cuts, by patch
import split
from style import *
A_=add(list(split.load(('trees','tray','lid','corbels')).values()))
for nm,Y in(('y=0',0.),('y=-57',-57.)):
    R=lambda y:A_.rotate([90,0,0]).slice(float(y))      # section at y -> (x,z)
    s=None
    for d in(-6.4,-4,-2,-.3,.3,2,4,6.4):
        q=R(Y+d); s=q if s is None else s^q
    f=R(Y-.3)^R(Y+.3); print(nm,'contact mm2',round(f.area()),'solid 6.4 mm both ways',round(s.area()))
    for q in sorted(s.offset(-2.1).decompose(),key=lambda q:-q.area())[:40]: 
        if q.area()>.2: print('  pin room',round(q.area(),1),np.round(q.bounds(),1).tolist())
