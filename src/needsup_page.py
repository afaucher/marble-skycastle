import json,base64,numpy as np
T=dict(back=('Back part',(.35,1,-.55),0),middle=('Middle part',(-.35,-1,-.55),0),front=('Front part (camshaft arches)',(-.3,1,-.5),1),frameF=('Wheel frame (lying flat)',(.6,-.5,-1),1),lidF=('Lid of the base box (upside down)',(.4,-.7,-1),1),tray=('Base box',(.4,-.7,-1),1)); O=[]
for k,(t,d,w) in T.items():
    j=json.load(open('../out/ns_%s.json'%k)); v=np.frombuffer(base64.b64decode(j['v']),'<f4').reshape(-1,3); f=np.frombuffer(base64.b64decode(j['f']),'<u4').reshape(-1,3); a=v[f]; n=np.cross(a[:,1]-a[:,0],a[:,2]-a[:,0]); n/=np.linalg.norm(n,axis=1)[:,None]+1e-12; ang=np.degrees(np.arcsin(np.clip(-n[:,2],-1,1))); z=a[:,:,2].mean(1)
    col=np.where((ang>64.5)&(ang<=71)&(z>.3),1,0).astype('u1')
    if k=='lidF': col[(ang>80)&(z>1)]=2
    m=[r for r in j['R'] if k!='lidF' and (r['kind']=='starts in mid-air' and r['area']>=1 and r['width']>.3 or r['kind']=='ledge' and r['width']>=1.4)]
    print(k,'exact size',np.ptp(v,axis=0).round(2),'marks',[(r['kind'],r['area'],r['width'],r['at']) for r in m])
    note={'back':'%d small spots','middle':'%d small spots','front':'%d thin strip'}.get(k); note=note%len(m) if note else {'frameF':'no support needed','lidF':'the whole plate hangs in the air','tray':'no support needed'}[k]
    O.append(dict(title=t,note=note,dir=d,wide=w,box=j['box'],v=j['v'],f=j['f'],col=base64.b64encode(col.tobytes()).decode(),marks=[r['at'] for r in m]))
open('../out/needsup.html','w').write(open('needsup_page.html').read().replace('__D__',json.dumps(O)))
