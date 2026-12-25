import json,base64,numpy as np,sys
sys.path.insert(0,'.')
from style import *
def load(p):
    return {q['n']:(np.frombuffer(base64.b64decode(q['v']),'<i2').reshape(-1,3)/100.,np.frombuffer(base64.b64decode(q['f']),'<u4').reshape(-1,3)) for q in json.load(open(p))['parts']}
N=load('../style/castle.json'); O=load('/home/user/marble/style/castle.json'); SK=('trees',)
def ang(v,f): a=v[f]; n=np.cross(a[:,1]-a[:,0],a[:,2]-a[:,0]); n/=np.linalg.norm(n,axis=1)[:,None]+1e-12; return np.degrees(np.arcsin(np.clip(-n[:,2],-1,1))),a[:,:,2].mean(1)
def cat(items):
    V=[];F=[];C=[];o=0
    for v,f,c in items: V.append(v);F.append(f+o);C.append(np.full(len(f),c,'u1') if np.isscalar(c) else c);o+=len(v)
    return np.concatenate(V),np.concatenate(F),np.concatenate(C)
def scene(title,note,items,dir,w=0,crop=None):
    v,f,c=cat(items)
    if crop is not None: k=((v[f].mean(1)>=crop[0])&(v[f].mean(1)<=crop[1])).all(1); f=f[k]; c=c[k]
    u=v[np.unique(f)]; return dict(title=title,note=note,dir=dir,wide=w,box=[float(x) for x in np.r_[u.min(0),u.max(0)]],marks=[],v=base64.b64encode(v.astype('<f4').tobytes()).decode(),f=base64.b64encode(f.astype('<u4').tobytes()).decode(),col=base64.b64encode(c.tobytes()).decode())
def under(D):
    r=[]
    for k,(v,f) in D.items():
        if k in('trees','tray','lid','rock','screw ring','cramps','dowels'): continue
        a,z=ang(v,f); r.append((v,f,np.where((a>64.5)&(a<71)&(z>.5),1,0).astype('u1')))
    return r
def m2(m): g=m.to_mesh(); return np.asarray(g.vert_properties)[:,:3].astype(float),np.asarray(g.tri_verts)
def mk(vf): return M(Mesh(vf[0].astype('f4'),vf[1].astype('u4')))
ol=mk(O['lid']); top=ol.trim_by_plane([0,0,1],.02); pl=ol.trim_by_plane([0,0,-1],-.02)
nl=mk(N['lid']); rg=mk(N['screw ring'])
P=[]
A=[scene('Old lid','Red: the two things that stop it lying flat',[(*m2(pl),0),(*m2(top.translate([0,0,.0])),2)],(.35,-.75,.8)),
   scene('New lid','Ring lifts out as its own piece (blue). The tab is gone, trimmed flush',[(*m2(nl),0),(*m2(rg.translate([0,0,28])),3)],(.35,-.75,.8)),
   scene('How the new lid prints','Upside down, flat on the bed: no supports',[(*m2(nl.rotate([180,0,0])),0)],(.35,-.75,.8)),
   scene('How the ring prints','Upside down too, 32 mm wide',[(*m2(rg.rotate([180,0,0])),3)],(.35,-.75,.7))]
B=[scene('Arches now in the live design','',under(O),(-.35,-1,-.55)),scene('Taller arches','',under(N),(-.35,-1,-.55)),
   scene('Close up: live design','',under(O),(.35,1,-.45),0,((-130,-5,30),(-20,45,120))),scene('Close up: taller arches','',under(N),(.35,1,-.45),0,((-130,-5,30),(-20,45,120)))]
allp=lambda D:[(v,f,4 if k=='rock' else 5 if k in('tray','lid') else 0) for k,(v,f) in D.items() if k not in SK]
C=[scene('With the mountain','Box 254 × 146 mm, 245 mm of stone above the lid',allp(O),(.55,-1,.5)),scene('Without it','Box 254 × 119 mm, 222 mm of stone above the lid',allp(N),(.55,-1,.5)),
   scene('With the mountain, from behind','',allp(O),(-.45,1,.45)),scene('Without it, from behind','',allp(N),(-.45,1,.45))]
def crop(D,b):
    r={}
    for k,vf in D.items():
        if k in('trees','tray','lid','rock','screw ring','cramps','dowels'): continue
        q=mk(vf)^box(*b)
        if not q.is_empty(): r[k]=m2(q)
    return r
cb=(-130,-20,-5,45,30,122); B[2]=scene('Close up: live design','',under(crop(O,cb)),(.35,1,-.45)); B[3]=scene('Close up: taller arches','',under(crop(N,cb)),(.35,1,-.45))
K='[[.8,.78,.74],[.94,.6,.1],[.88,.1,.1],[.2,.45,.85],[.62,.6,.57],[.55,.57,.6]]'
for nm,S,h,p in(('lid',A,'What has to come off the lid',''),('arches',B,'Undersides, seen from below','Orange: slopes of 65–70°, where each layer hangs out by a whole line width'),('mountain',C,'With and without the mountain','')):
    t=open('needsup_page.html').read(); i=t.index('<h1>'); j=t.index('<div id=g>'); t=t[:i]+f'<h1>{h}</h1><p>{p}</p>'+t[j:]; i=t.index('K=[['); j=t.index(']];',i)+2; t=t[:i]+'K='+K+t[j:]; open(f'../out/shot_{nm}.html','w').write(t.replace('__D__',json.dumps(S)))
