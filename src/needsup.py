"""Where does each big print still need support? One part per process: finds starts-in-air, ledges and bridges, plus the 55-70 deg 'rough' faces, and writes a mesh for the picture."""
import sys,json,base64
from style import *; import split,trimesh,manifold3d as mf; J=mf.JoinType
W=sys.argv[1]; H=.4; off=H*np.tan(np.radians(70))
if W in('tray','lid','screw ring'):
    D=split.load(skip=(),extra=True); m=D[W]
else:
    m=split.cut(add(list(split.load().values())),W); m=add([x for x in m.decompose() if x.volume()>=30])
FL="F" in sys.argv
if W=='frame': m=m.rotate([-90 if FL else 90,0,0])          # lies on its flat face y=0.. on the bed
if W in('lid','screw ring') and FL: m=m.rotate([180,0,0])
b=m.bounding_box(); m=m.translate([0,0,-b[2]]); b=m.bounding_box(); R=[]; prev=None
for z in np.arange(H/2,b[5],H):
    c=m.slice(float(z))
    if prev is not None and not c.is_empty():
        a=(c-prev.offset(off,J.Round,2.,12)).offset(-.1,J.Miter,2.,4)
        for q in ([] if a.is_empty() else a.decompose()):
            if q.area()<.6: continue
            B=q.bounds(); lo,hi=0,40.
            for _ in range(8):
                r=(lo+hi)/2
                if q.offset(-r,J.Miter,2.,4).is_empty(): hi=r
                else: lo=r
            piece=[k for k in c.decompose() if not (k^q).is_empty()]; isl=all((k^prev).is_empty() for k in piece)
            # held all round? walk along the rim: directions in which solid below lies within reach
            anc=(q.offset(off+.5,J.Round,2.,12)^prev); cx,cy=(B[0]+B[2])/2,(B[1]+B[3])/2; n=0
            if not anc.is_empty():
                P_=np.concatenate(anc.to_polygons())-[cx,cy]; an=np.sort(np.arctan2(P_[:,1],P_[:,0])); gap=np.max(np.diff(np.r_[an,an[0]+2*np.pi])); n=float(np.degrees(gap))
            kind='starts in mid-air' if isl else 'bridge' if n<190 else 'ledge'
            l2,h2=0,40.
            for _ in range(9):
                r2=(l2+h2)/2
                if (q-prev.offset(r2,J.Round,2.,24)).is_empty(): h2=r2
                else: l2=r2
            R.append(dict(reach=round(h2,1),kind=kind,area=round(q.area(),1),width=round(2*lo+.2,1),at=[round(cx,1),round(cy,1),round(float(z),1)],box=[round(B[2]-B[0],1),round(B[3]-B[1],1)]))
    prev=c
g=m.to_mesh(); V=np.asarray(g.vert_properties)[:,:3]; F=np.asarray(g.tri_verts); t=trimesh.Trimesh(V,F,process=False); n=t.face_normals; ce=t.triangles_center
ang=np.degrees(np.arcsin(np.clip(-n[:,2],-1,1))); rough=(ang>55)&(ce[:,2]>.3)&(ang<=70.5); flat=(ang>70.5)&(ce[:,2]>.3); A=t.area_faces
json.dump(dict(name=W,box=[round(x,1) for x in b],R=R,col=base64.b64encode((rough*1+flat*2).astype('u1').tobytes()).decode(),v=base64.b64encode(V.astype('<f4').tobytes()).decode(),f=base64.b64encode(F.astype('<u4').tobytes()).decode()),open('../out/ns_%s%s.json'%(W,'F' if FL else ''),'w'))
st=(ang>64.5)&(ang<=70.5)&(ce[:,2]>.3); print('   64.5-70.5 deg (each 0.2 mm layer hangs a whole line width out): %.0f mm2; 55-64.5: %.0f; at 0.12 mm layers only faces over 74 deg do that: %.0f'%(A[st].sum(),A[(ang>55)&(ang<=64.5)&(ce[:,2]>.3)].sum(),A[(ang>74)&(ce[:,2]>.3)].sum()))
print('==',W,'size',[round(b[i+3]-b[i]) for i in range(3)],'bed contact %.0f'%m.slice(.1).area(),'faces 55-70: %.0f flatter: %.0f mm2'%(A[rough].sum(),A[flat].sum()))
for k in('starts in mid-air','ledge','bridge'):
    q=sorted([r for r in R if r['kind']==k],key=lambda r:-r['width']*r['area']**.5); print('  ',k,len(q),[(r['area'],r['width'],r['at'],r['box']) for r in q[:(60 if "ALL" in sys.argv else 9)]])
