import json,base64,numpy as np,slope_plate as sp; from entry_rig import *
m=sp.plate(); g=m.to_mesh(); V=np.asarray(g.vert_properties)[:,:3]; F=np.asarray(g.tri_verts); C=np.zeros(len(F),'u1'); off=len(V); Vs=[V];Fs=[F];Cs=[C]
for d,gv,y in sp.rows():
    i=8; b=M.sphere(4,48).translate([float(sp.XY[i,0]),float(sp.XY[i,1]+y),float(sp.cz(d)[i])]).to_mesh(); v=np.asarray(b.vert_properties)[:,:3]; f=np.asarray(b.tri_verts); Vs.append(v); Fs.append(f+off); Cs.append(np.ones(len(f),'u1')); off+=len(v)
V=np.concatenate(Vs);F=np.concatenate(Fs);C=np.concatenate(Cs); D=[dict(title='Road slope test, printed as one piece',dir=[.75,-.75,.85],box=[float(x) for x in np.r_[V.min(0),V.max(0)]],marks=[],v=base64.b64encode(V.astype('<f4').tobytes()).decode(),f=base64.b64encode(F.astype('<u4').tobytes()).decode(),col=base64.b64encode(C.tobytes()).decode(),wide=1,note='')]
t=open('needsup_page.html').read(); i=t.index('<h1>'); j=t.index('<div id=g>'); t=t[:i]+t[j:]; t=t.replace('.c.w{height:430px}','.c.w{grid-column:1/3;height:900px}').replace('[.94,.63,.13]','[.35,.38,.42]').replace('[.79,.77,.74]','[.80,.84,.42]').replace('__D__',json.dumps(D)); open('../out/slope_shot.html','w').write(t)
