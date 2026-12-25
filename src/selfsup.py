# Make one printed part self supporting. Works down from the top layer: whatever lies further out than the limit from the layer
# below gets a sloped corbel (or an arch, between two sides). Never enters the space of moving parts or balls. Leftovers are reported.
import json,base64,sys,time
from style import *
import manifold3d as mf
t0=time.time(); W=sys.argv[1]; H=.2; off=H*np.tan(np.radians(69.)); Rn,Mi=mf.JoinType.Round,mf.JoinType.Miter
import split; P=[m_ for n_,m_ in split.load(('trees','tray','lid','corbels')).items()]; cut=lambda m:split.cut(m,W)
m=cut(add(P)); z_=np.load('../out/forbid.npz'); fb=cut(M(Mesh(z_['v'].astype('f4'),z_['f'].astype('u4')))); top=m.bounding_box()[5]; n=int(top/H)+1
S=[m.slice((i+.5)*H) for i in range(n)]; big=lambda b,r:mf.CrossSection([[(b[0]-r,b[1]-r),(b[2]+r,b[1]-r),(b[2]+r,b[3]+r),(b[0]-r,b[3]+r)]])
F=[]; left=[]; cnt=0
for i in range(n-1,0,-1):
    if S[i].is_empty(): continue
    A=(S[i]-S[i-1].offset(off,Rn,2.,12)).offset(-.08,Mi,2.,4)
    if A.is_empty(): continue
    add_=[]; fbs=None
    for q in A.decompose():
        if q.area()<.5: continue
        b=q.bounds(); w=big(b,36.); s=S[i-1]^w; q2=q.offset(.1,Mi,2.,4)
        if s.is_empty(): left.append((round(q.area(),1),'nothing near',[round((b[0]+b[2])/2),round((b[1]+b[3])/2),round(i*H,1)])); continue
        lo,hi=off,34.
        if not (q2-s.offset(hi,Rn,2.,16)).is_empty(): left.append((round(q.area(),1),'too far',[round((b[0]+b[2])/2),round((b[1]+b[3])/2),round(i*H,1)])); continue
        for _ in range(8):
            d=(lo+hi)/2
            if (q2-s.offset(d,Rn,2.,16)).is_empty(): hi=d
            else: lo=d
        reach=q.offset(off+.6,Rn,2.,12)
        if (q2^s.offset(off*1.05,Rn,2.,12)).is_empty():      # hangs free: a narrow arm along the shortest way to the stone beside it
            l2,h2=off,40.
            for _ in range(8):
                d=(l2+h2)/2
                if (q^s.offset(d,Rn,2.,16)).area()<.02: l2=d
                else: h2=d
            n1=q^s.offset(h2,Rn,2.,16); c1=n1.bounds(); c1=((c1[0]+c1[2])/2,(c1[1]+c1[3])/2); n2=s^mf.CrossSection.circle(h2+.4,48).translate(c1)
            if not n2.is_empty(): n2=max(n2.decompose(),key=lambda u:u.area()); e=n2.bounds(); e=((e[0]+e[2])/2,(e[1]+e[3])/2); reach=reach+mf.CrossSection.batch_hull([mf.CrossSection.circle(1.,16).translate(c1),mf.CrossSection.circle(1.,16).translate(e)]).offset(.6,Rn,2.,12)
        fl=(S[i]^reach^s.offset(max(hi-off,.05),Rn,2.,16))-s
        if fbs is None: fbs=fb.slice((i-.5)*H).offset(.25,Rn,2.,8)+fb.slice((i-.05)*H).offset(.25,Rn,2.,8)
        fl=(fl-fbs).offset(-.05,Mi,2.,4).offset(.05,Mi,2.,4)
        if not fl.is_empty(): add_.append(fl); cnt+=1
    if add_:
        g=mf.CrossSection.batch_boolean(add_,mf.OpType.Add); S[i-1]=S[i-1]+g; F.append(M.extrude(g,H+.02).translate([0,0,(i-1)*H]))
fm=add(F); fm=fm.simplify(.04) if hasattr(fm,'simplify') else fm
# what is still unsupported afterwards
isl=[]; air=[]
for i in range(1,n):
    if S[i].is_empty(): continue
    A=(S[i]-S[i-1].offset(H*np.tan(np.radians(71.)),Rn,2.,12)).offset(-.1,Mi,2.,4)
    if A.is_empty(): continue
    for q in A.decompose():
        if q.area()<.6: continue
        b=q.bounds(); near=not (q.offset(.15,Mi,2.,4)^S[i-1].offset(off*1.1,Rn,2.,12)).is_empty(); (air if near else isl).append((round(q.area(),1),[round((b[0]+b[2])/2),round((b[1]+b[3])/2),round(i*H,1)],[round(b[2]-b[0],1),round(b[3]-b[1],1)]))
fz=fm.to_mesh(); np.savez(f'../out/fill_{W}.npz',v=np.asarray(fz.vert_properties)[:,:3],f=np.asarray(fz.tri_verts))
print(W,'corbel layers',cnt,'volume %.0f mm3'%fm.volume(),'tris',fm.num_tri(),'| still over: area %.0f'%sum(q[0] for q in air+isl),'islands',len(isl),'%.0fs'%(time.time()-t0))
print('  not filled',sorted(left,key=lambda q:-q[0])[:8]); print('  islands',sorted(isl,key=lambda q:-q[0])[:12]); print('  attached',sorted(air,key=lambda q:-q[0])[:14])
