import json,base64,numpy as np; from tip_rig import *
def scene(title,L,dir):
    V=[];F=[];C=[];o=0
    for m,c in L: g=m.to_mesh(); v=np.asarray(g.vert_properties)[:,:3]; f=np.asarray(g.tri_verts); V.append(v);F.append(f+o);C.append(np.full(len(f),c,'u1'));o+=len(v)
    V=np.concatenate(V);F=np.concatenate(F);C=np.concatenate(C); return dict(title=title,note='',dir=dir,box=[float(x) for x in np.r_[V.min(0),V.max(0)]],marks=[],v=base64.b64encode(V.astype('<f4').tobytes()).decode(),f=base64.b64encode(F.astype('<u4').tobytes()).decode(),col=base64.b64encode(C.tobytes()).decode(),wide=True)
fk=add(forks); ball=lambda x,y,z:M.sphere(4,40).translate([x,y,z]); cw=add([M.sphere(4,32).translate([-6.5,q*4.4,-9.6]).rotate([0,4.,0]) for q in(-1,1)])
A=[pose(0,4),pose(1,4)]; W=[cw.translate([XL,0,ZT]),cw.mirror((1,0,0)).translate([XR,0,ZT-DZ])]
D=[scene('Put together',[(body,0),(fk,2),(A[0]+A[1],3),(add(pins)+add(W)+ball(25.6,0,190.2),1)],[.25,-1,.45])]
import trimesh
def stl(n): t=trimesh.load('../testpiece/%s.stl'%n); return M(Mesh(np.asarray(t.vertices,'f4'),np.asarray(t.faces,'u4')))
D.append(scene('As printed: stand, forks, arms',[(stl('tip_stand'),0),(stl('tip_forks').translate([110,0,0]),2),(stl('tip_arms').translate([110-stl('tip_arms').bounding_box()[0],25,0]),3)],[.5,-1,.6]))
t=open('needsup_page.html').read(); i=t.index('<h1>'); j=t.index('<div id=g>'); t=t[:i]+t[j:]; t=t.replace('.c.w{height:430px}','.c.w{grid-column:1/3;height:900px}').replace('[.94,.63,.13],[.88,.1,.1]]','[.4,.43,.48],[.25,.55,.6],[.93,.72,.12]]').replace('__D__',json.dumps(D)); open('../out/tip_shot.html','w').write(t)
