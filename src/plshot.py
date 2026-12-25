"""picture of finished STL files: plshot.py out.png 'title|dx,dy,dz|a.stl:col:x:y[,b.stl:...]' ..."""
import sys,json,base64,numpy as np,trimesh
D=[]
for a in sys.argv[2:]:
    ti,di,fs=a.split('|'); V=[];F=[];C=[];o=0
    for q in fs.split(','):
        n,c,x,y=q.split(':'); t=trimesh.load(n); v=t.vertices+[float(x),float(y),0]; V.append(v);F.append(t.faces+o);C.append(np.full(len(t.faces),int(c),'u1'));o+=len(v)
    V=np.concatenate(V);F=np.concatenate(F); D.append(dict(title=ti,note='',dir=[float(x) for x in di.split(',')],box=[float(x) for x in np.r_[V.min(0),V.max(0)]],marks=[],wide=True,v=base64.b64encode(V.astype('<f4').tobytes()).decode(),f=base64.b64encode(F.astype('<u4').tobytes()).decode(),col=base64.b64encode(np.concatenate(C).tobytes()).decode()))
t=open('needsup_page.html').read(); i=t.index('<h1>'); j=t.index('<div id=g>'); t=t[:i]+t[j:]; t=t.replace('.c.w{height:430px}','.c.w{grid-column:1/3;height:900px}').replace('[.94,.63,.13],[.88,.1,.1]]','[.4,.43,.48],[.25,.55,.6],[.93,.55,.12]]').replace('__D__',json.dumps(D)); open('../out/pl.html','w').write(t)
js=open('slope_shot.js').read().replace('slope_shot.html','pl.html').replace('../out/road_slopes.png',sys.argv[1]); open('/tmp/pl.js','w').write(js)
