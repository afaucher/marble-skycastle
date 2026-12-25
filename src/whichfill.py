# biggest pieces of automatic filler: where, and which original part they hang on
import split
from style import *
d=split.load(('trees','tray','lid')); c=d['corbels']; L=sorted(c.decompose(),key=lambda q:-q.volume()); print(len(L),'pieces, total',round(c.volume()))
for q in L[:int(sys.argv[1])]: b=np.round(q.bounding_box()).astype(int); print(round(q.volume()),[(int(b[i]+b[i+3])//2) for i in range(3)],'size',(b[3:]-b[:3]).tolist())
