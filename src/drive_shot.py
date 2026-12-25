import drive_rig as D; from drive_rig import *; import json,base64,sys
main,st,wd,mp=placed(); f=frame(); ring=cyl(11.99,0,7,n=64)-cyl(4.49,-1,8,n=64)
br=[AX(ring).translate([XA-3.5,0,ZA]),AX(ring).translate([XB-3.5,0,ZA]),ring.translate([0,0,-1.95])]; W=[wedge().rotate([90,0,90]).translate([x-3,-23,ZR+.02]) for x in(XA,XB)]+[gwedge().rotate([90,0,0]).translate([F-2.2,11.,ZR+1.02])]
pw=[(m,2) for g in(main,st,wd,mp) for m in g.values()]; D_=[]
def sc(ti,L,di):
    V=[];F_=[];C=[];o=0
    for m,c in L: t=tm(m); V.append(t.vertices);F_.append(t.faces+o);C.append(np.full(len(t.faces),c,'u1'));o+=len(t.vertices)
    V=np.concatenate(V);F_=np.concatenate(F_); D_.append(dict(title=ti,note='',dir=di,box=[float(x) for x in np.r_[V.min(0),V.max(0)]],marks=[],wide=True,v=base64.b64encode(V.astype('<f4').tobytes()).decode(),f=base64.b64encode(F_.astype('<u4').tobytes()).decode(),col=base64.b64encode(np.concatenate(C).tobytes()).decode()))
A=[(f,0)]+[(b,1) for b in br+W]+pw
sc('Standing as used',A,[-.5,-1,.55]); up=lambda L:[(m.rotate([180,0,0]),c) for m,c in L]; sc('Upside down, as it is put together',up(A),[.5,-1,.9])
sc('Plate 1: frame',[(f.rotate([180,0,0]),0)],[.5,-1,.9]); sc('Plate 2: moving parts',[(m,2) for m in plate()],[.2,-1,1.2])
t=open('needsup_page.html').read(); i=t.index('<h1>'); j=t.index('<div id=g>'); t=t[:i]+t[j:]; t=t.replace('.c.w{height:430px}','.c.w{height:620px}').replace('[.94,.63,.13],[.88,.1,.1]]','[.4,.43,.48],[.93,.55,.12]]').replace('__D__',json.dumps(D_)); open('../out/drive_pl.html','w').write(t)
open('drive_tmp.js','w').write(open('slope_shot.js').read().replace('slope_shot.html','drive_pl.html').replace('../out/road_slopes.png','../out/drive_rig.png'))
