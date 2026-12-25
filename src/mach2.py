"""Machine data with stair-flight arms, and without the parts the stone now replaces."""
import json,base64,numpy as np
s=open('export2.py').read(); s=s[:s.index("h = open('page2.html')")]; exec(s)
from stairarm import arm; from entry_rig import tm
D=json.loads(json.dumps(D,default=n)); json.dump(D,open('../out/mach_full.json','w'))
keep=[]
for o in D['S']:
    if o.get('role') in('frame','hub','guide','deck') or o.get('name')=='usb': continue
    if o.get('role')=='steel' and abs(np.linalg.norm(np.subtract(o['a'],o['b']))-12)>.01: continue
    if o.get('spin')=='wg': o['a'][1]=-11.5                      # longer, so the box can hold both ends of this shaft
    if str(o.get('spin','')) in('u1','u2','u3'): o['a'][1]=-9.5        # wheel shafts reach a front bearing too
    keep.append(o)
A=[]
for i in range(4):
    m=arm(i>0,6.5); m=m if i%2==0 else m.mirror((1,0,0)); t=tm(m); A.append(dict(v=base64.b64encode((t.vertices*100).round().astype('<i2').tobytes()).decode(),f=base64.b64encode(t.faces.astype('<u2').tobytes()).decode()))
D.update(S=keep,R=[],posts=[],arm=D['arm']|dict(cx=6.5,mesh=A)); json.dump(D,open('../out/mach.json','w'),separators=(',',':')); print('kept',len(keep),'MB',len(json.dumps(D))/1e6)
