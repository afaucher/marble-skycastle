# The three printed castle parts: flat cuts at y=0 (wheels, screw, tipping arms) and y=-57 (camshaft).
# Over the top wheel the road belongs to the middle part, and its far rail is a small separate piece so the wheel can go in.
import json,base64
from style import *
EXTRA=('forks','cramps','dowels','screw ring')      # small loose pieces, not part of the big prints
def load(skip=('trees','tray','lid'),extra=False):
    o={}
    for p in json.load(open('../style/castle.json'))['parts']:
        if p['n'] in skip or p['n'] in EXTRA and not extra: continue
        v=np.frombuffer(base64.b64decode(p['v']),'<i2').reshape(-1,3)/100.; f=np.frombuffer(base64.b64decode(p['f']),'<u4').reshape(-1,3); o[p['n']]=M(Mesh(v.astype('f4'),f.astype('u4')))
    return o
OVER=box(-130,-96.5,-.01,9,176,205); YFR=7.0
rg_=lambda z,x0,x1:M.cylinder(YFR+.01,39.65,39.65,160).rotate([-90,0,0]).translate([-72,-.01,z])^box(x0,x1,-1,9,-1,260)
FRAME=rg_(44,-89.2,0)+box(-72,-32.35,-.01,YFR,-1,44)+box(-36,-31,-.01,YFR,40,54)+rg_(104,-130,-54.8)+rg_(164,-99.6,0)+(rg_(164,-99.6,0).transform([[1,0,0,0],[0,1,0,0],[0,-.47,1,.47*YFR]])^box(-99.6,0,-1,YFR,164,260))-OVER      # wheel frame: goes on after the wheels, before their gears
GAPS=add([M.cylinder(.95,31.4,31.4,128).rotate([-90,0,0]).translate([-72,YFR-.02,z]) for z in(44,104,164)])      # the gears slide past here when the back goes on
NAMES=('back','frame','middle','front')
def cut(m,W):
    m=m.trim_by_plane([0,0,1],0.); hi=m.trim_by_plane([0,1,0],0.); lo=m.trim_by_plane([0,-1,0],0.)
    if W=='back': return hi-OVER-FRAME-GAPS
    if W=='frame': return hi^FRAME
    if W=='middle': return lo.trim_by_plane([0,1,0],-57.)+(hi^OVER)
    return lo.trim_by_plane([0,-1,0],57.)
