# back part around each fork: occupied section by y, and the space the swinging arm needs
import assemble as Q, split, pickle
from style import *
A_=add(list(split.load(('trees','tray','lid','rock','corbels')).values())); bk=split.cut(A_,'back')
for i in range(4):
    x=64. if i%2==0 else 100.; z=181.-31*i; s=1 if i%2==0 else -1
    print('fork',i,'x',x,'z',z)
    for y in(8.2,12,17,17.8,19.6,20.4,21.5,23.5):
        c=(bk^box(x-22,x+22,y-.05,y+.05,z-16,z+16)).rotate([90,0,0]).slice(float(y)); print('  y',y,[np.round([q.bounds()[0]-x,q.bounds()[1]-z,q.bounds()[2]-x,q.bounds()[3]-z],1).tolist() for q in sorted(c.decompose(),key=lambda q:-q.area())[:5]])
