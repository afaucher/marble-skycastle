# The three printed castle parts: flat cuts at y=0 (wheels, screw, tipping arms) and y=-57 (camshaft).
# Over the top wheel the road belongs to the middle part, and its far rail is a small separate piece so the wheel can go in.
import json,base64
from style import *
def load(skip=('trees','tray','lid')):
    o={}
    for p in json.load(open('../style/castle.json'))['parts']:
        if p['n'] in skip: continue
        v=np.frombuffer(base64.b64decode(p['v']),'<i2').reshape(-1,3)/100.; f=np.frombuffer(base64.b64decode(p['f']),'<u4').reshape(-1,3); o[p['n']]=M(Mesh(v.astype('f4'),f.astype('u4')))
    return o
OVER=box(-130,-96.5,-.01,9,176,205); CHEEK=box(-96.5,-70.5,0,8.5,176,197.5)
def cut(m,W):
    m=m.trim_by_plane([0,0,1],0.); hi=m.trim_by_plane([0,1,0],0.); lo=m.trim_by_plane([0,-1,0],0.)
    if W=='back': return hi-OVER-CHEEK
    if W=='cheek': return hi^CHEEK
    if W=='middle': return lo.trim_by_plane([0,1,0],-57.)+(hi^OVER)
    return lo.trim_by_plane([0,-1,0],57.)
