"""Pins and keys that locate and hold the printed parts. Run last: after castle4, selfsup and addcorbels. 2 x 12 mm steel dowels; printed bow-tie keys."""
import json,base64,split
from style import *
P=json.load(open('../style/castle.json')); P['parts']=[p for p in P['parts'] if p['n'] not in('cramps','dowels')]
A_=add(list(split.load(('trees','tray','lid')).values())); LID=split.load(('trees',))['lid']; FR,OV=split.FRAME,split.OVER; fb=np.load('../out/forbid.npz'); FB=M(Mesh(fb['v'].astype('f4'),fb['f'].astype('u4')))
R_=1.05
def pts(cs,m,st=1.5):      # grid points inside a section shrunk by m
    c=cs.offset(-m); o=[]
    for q in c.decompose():
        b=q.bounds(); X=np.arange(b[0]+.2,b[2],st); Z=np.arange(b[1]+.2,b[3],st)
        X=X if len(X) else [(b[0]+b[2])/2]; Z=Z if len(Z) else [(b[1]+b[3])/2]
        o+=[(float(x),float(z)) for x in X for z in Z if (q^M_c(x,z)).area()>.003]
    return np.array(o)
M_c=lambda x,z:CS([[(x-.05,z-.05),(x+.05,z-.05),(x+.05,z+.05),(x-.05,z+.05)]])
def spread(p,k,near=(),far=16.):      # well spread choice
    ch=list(near); out=[]; c=p.mean(0)
    for _ in range(k):
        d=np.min([np.hypot(*(p-q).T) for q in ch],0) if ch else np.hypot(*(p-c).T)
        i=int(np.argmax(d)); 
        if ch and d[i]<far: break
        ch.append(p[i]); out.append(p[i])
    return out
def solid_y(m,ys):
    r=m.rotate([90,0,0]); s=None      # (x,y,z)->(x,-z,y): section at height y, second coordinate is -z
    for y in ys: q=r.slice(float(y)); s=q if s is None else s^q
    return s
hole=[]; dow=[]; J={}
def ydow(name,m,y0,ya,yb,k,mar=2.1):
    p=pts(solid_y(m,np.linspace(ya,yb,9)),mar); 
    if not len(p): print(name,'no room'); return
    s=spread(p,k); J[name]=[[round(float(a),1),y0,round(float(-b),1)] for a,b in s]; c=(ya+yb)/2
    for a,b in s: hole.append(M.cylinder(yb-ya-.1,R_,R_,24).rotate([-90,0,0]).translate([a,ya+.05,-b])); dow.append(M.cylinder(12,1,1,24).rotate([-90,0,0]).translate([a,c-6,-b]))
    print(name,J[name])
nofr=A_-FR-OV-box(106,114,-20,20,202,218)-box(50,58,-20,20,202,218)-box(-54,-44,-20,20,192,208); ydow('middle to back',nofr,0.,-6.3,6.3,6)
ydow('middle to wheel frame',(A_^(FR+box(-140,-30,-20,0,0,260))),0.,-6.5,5.9,4,1.7)
ydow('front to middle',A_,-57.,-63.3,-50.7,5)
# castle to box: straight pins under the feet, each with a boss below the lid
ROCK=[]; NR=add([m for n,m in split.load(('trees','tray','lid')).items()])
def foot(m):
    S=None
    for z in np.linspace(.2,6.3,7): q=m.slice(float(z)); S=q if S is None else S^q
    return S
L_=LID.slice(-.3)^LID.slice(-1.5)^LID.slice(-2.7)
mv=FB.slice(-1.)+FB.slice(-3.)+FB.slice(-4.5)+FB.slice(-6.2)
ok_=lambda S:(lambda p:p[[abs(y)>3 and abs(y+57)>3 and abs(x)<119 and -72<y<37 and not(x<-56 and abs(y)<20) for x,y in p]] if len(p) else p)(pts((S^L_.offset(-1.))-mv.offset(2.6),2.2,2.))
s=spread(ok_(foot(NR)),4,far=30)
for r_ in sorted(ROCK,key=lambda r:-r.volume()):      # rocks that print on their own get a pin or two as well
    if (r_.translate([0,0,.0])^NR).volume()<1: q=ok_(foot(r_)); t=spread(q,2,far=14) if len(q) else []; print('loose rock',np.round(r_.bounding_box()).astype(int).tolist(),'pins',len(t)); s=s+t
for p in json.load(open('../out/wallpins.json')):
    q=ok_(foot(NR)^CS([[(p[0]-4,p[1]-4),(p[0]+4,p[1]-4),(p[0]+4,p[1]+4),(p[0]-4,p[1]+4)]]))
    if len(q) and all(np.hypot(*(np.array(p)-t))>12 for t in s): s.append(q[np.argmin(np.hypot(*(q-p).T))])
    else: print('no pin at',p,len(q))
J['castle to box']=[[round(float(a),1),round(float(b),1),0.] for a,b in s]; print('castle to box',J['castle to box']); boss=[]; lidh=[]
for x,y in s: x,y=float(x),float(y); hole.append(cyl(R_,-.1,6.3,x=x,y=y,n=24)); lidh.append(cyl(R_,-6,1,x=x,y=y,n=24)); boss.append(cyl(3.2,-6.9,-2.9,x=x,y=y,n=32)); dow.append(cyl(1.,-5.9,6.1,x=x,y=y,n=24))
# bow-tie keys, like a mason's iron cramps: long axis across the cut
def bow(L,n,e,d,g=0.): o=[(-e-g,-L-g),(e+g,-L-g),(n+g,0),(e+g,L+g),(-e-g,L+g),(-n-g,0)]; return M.extrude(CS([o]),d+g)      # lies in x-y, sunk along +z
def place(m,c,nrm):      # nrm = way it is pushed in
    c=list(map(float,c)); return (m if nrm=='z' else m.rotate([0,90,0]) if nrm=='x' else m.rotate([0,-90,0])).translate(c)
KY=[]; cr=[]
def key(c,nrm,sz):
    k=place(bow(*sz),c,nrm); room=place(bow(sz[0]+1,sz[2]+1,sz[2]+1,sz[3]+1),c,nrm); f=((room^SO)-FB).volume()/room.volume(); return f,k,place(bow(*sz,g=.1).translate([0,0,-.1]),c,nrm)
LOW=A_.trim_by_plane([0,0,-1],-12.); SO=LOW-add([d.scale([1,1,1])+d.translate([.8,0,0])+d.translate([-.8,0,0])+d.translate([0,0,.8])+d.translate([0,0,-.8]) for d in dow]); big_=(7.,2.,3.6,5.); mid_=(6.,1.6,2.9,3.4); sm_=(5.,1.,1.8,2.4)
for Y,k_ in((0.,2),(-57.,3)):
    c=[]
    for x in np.arange(-120,124,2.): 
        f,k,h=key((x,Y,0),'z',big_)
        if f>.985: c.append(x)
    c=np.array(c); print('foot keys possible at y',Y,c.tolist() if len(c)<25 else (len(c),c.min(),c.max()))
    if len(c):
        ch=[c[0]] if k_==1 or np.ptp(c)<20 else [c[np.argmin(abs(c-t))] for t in np.linspace(c.min(),c.max(),k_)]
        for x in dict.fromkeys(ch): _,k,h=key((x,Y,0),'z',big_); cr.append(k); KY.append(h); J.setdefault('keys',[]).append([float(x),Y,0.])
SO=A_^box(-140,140,-20,20,190,215)
for c,n_,sz in(((-46,0,200),'-x',mid_),((111.4,0,210),'-x',sm_),((52.6,0,210),'x',sm_)):
    f,k,h=key(c,n_,sz); print('key',c,'stone round it %.2f'%f); cr.append(k); KY.append(h); J['keys'].append(list(map(float,c)))
cut_=add(hole+KY)
enc=lambda n,mat,m:(lambda k:dict(n=n,m=mat,v=base64.b64encode(np.round(np.asarray(k.vert_properties)[:,:3]*100).astype('<i2').tobytes()).decode(),f=base64.b64encode(np.asarray(k.tri_verts).astype('<u4').tobytes()).decode()))(m.to_mesh())
allp=split.load(('trees','tray')); 
for p in P['parts']:
    n=p['n']
    if n in('trees','tray') or n in split.EXTRA: continue
    m=allp[n]; q=(m-cut_) if n!='lid' else m+add(boss)-add(lidh)
    if abs(q.volume()-m.volume())>1e-3: p.update(enc(n,p['m'],q))
P['parts']+=[enc('cramps','cap',add(cr)),enc('dowels','cap',add(dow))]; json.dump(P,open('../style/castle.json','w')); json.dump(J,open('../out/joints.json','w'))
print('dowels',len(dow),'keys',len(cr),'| dowels in moving space %.2f'%(add(dow)^FB).volume(),'keys %.2f'%(add(cr)^FB).volume(),'| dowel wall check: outside stone %.2f'%(add(dow)-A_-LID-add(boss)).volume())
