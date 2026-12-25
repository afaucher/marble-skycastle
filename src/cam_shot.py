from cam_rig import *; import json,base64
def scene(t_,L,d):
    V=[];F=[];C=[];o=0
    for m,c in L:
        t=tm(m.rotate([0,-A,0])); V.append(t.vertices);F.append(t.faces+o);C.append(np.full(len(t.faces),c,'u1'));o+=len(t.vertices)
    V=np.concatenate(V);F=np.concatenate(F); return dict(title=t_,note='',dir=d,box=[float(x) for x in np.r_[V.min(0),V.max(0)]],marks=[],wide=True,v=base64.b64encode(V.astype('<f4').tobytes()).decode(),f=base64.b64encode(F.astype('<u4').tobytes()).decode(),col=base64.b64encode(np.concatenate(C).tobytes()).decode())
s1,s2=shafts(); L=[(frame(),0)]+[(cam(i).translate([i*P,0,0]),2) for i in range(N)]+[(add(step()).translate([i*P,0,float(RC+E*np.sin(np.radians(PH0+DPH*i)))]),1) for i in range(N)]+[(q,2) for q in(s1,camgear(),collar(XX+4.75))]+[(drvpose(q),2) for q in(drvgear(),crank(),s2,collar(T1+.7),spacer())]
D=json.dumps([scene("Camshaft test, crank side",L,[.5,1,.35]),scene('Camshaft test, other side',L,[.35,-1,.3])]); h=open('../out/pl_cam.html').read(); import re
j=h.index('const D=') if 'const D=' in h else None; open('/tmp/claude-0/s/769603391073/scratchpad/D.json','w').write(D)
t=open('needsup_page.html').read(); i=t.index('<h1>'); j=t.index('<div id=g>'); t=t[:i]+t[j:]; t=t.replace('.c.w{height:430px}','.c.w{grid-column:1/3;height:900px}').replace('[.94,.63,.13],[.88,.1,.1]]','[.4,.43,.48],[.25,.55,.6],[.93,.55,.12]]').replace('__D__',D); open('../out/pl_cam.html','w').write(t)
