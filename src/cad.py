"""Real Bambu CAD -> small meshes in machine coordinates."""
import cadquery as cq, numpy as np, trimesh, glob, base64, json, fast_simplification as fs
from arch import *
D='/home/user/marble/cad_dl/x/CyberBrick Module CAD Models/'; out=[]; solids(); X0=82.2
def put(name,mat,v,f,rep=True):
    lo,hi=v.min(0),v.max(0); q=np.round(v*200).astype('<i2'); out.append(dict(n=name,m=mat,v=base64.b64encode(q.tobytes()).decode(),f=base64.b64encode(np.asarray(f,'<u2').tobytes()).decode()))
    if rep: BB.append((name,lo,hi)); print(name,len(f),'faces',lo.round(1),hi.round(1))
BB=[]
o=cq.importers.importStep(glob.glob(D+'030*/*Reducer*.stp')[0]).solids().vals()
def tess(s,t=.12,a=.45):
    v,f=s.tessellate(t,a); m=trimesh.Trimesh(np.array([p.toTuple() for p in v]),f); m.merge_vertices(); return m
W=lambda v: np.c_[X0-v[:,1],MY+v[:,2]-11.15,LZ-v[:,0]]
for i,(n,k) in {0:('g26','power'),1:('g36','power'),2:('g28','power'),3:('clutch gear','power'),4:('output shaft','power'),9:('pinion','power'),5:('pin','motor'),6:('pin','motor'),7:('motor','motor'),10:('housing','case'),11:('housing','case')}.items():
    m=tess(o[i])
    if len(m.faces)>6000: v,f=fs.simplify(m.vertices.astype('f4'),m.faces,target_count=6000); m=trimesh.Trimesh(v,f)
    put(n,k,W(m.vertices),m.faces)
def stl(pat,n,c,rot=None,target=5000,big=False,clip=0):
    if big: m=tess(max(cq.importers.importStep(glob.glob(D+pat)[0]).solids().vals(),key=lambda s:s.Volume()))
    else: m=trimesh.load(glob.glob(D+pat)[0],force='mesh')
    if len(m.faces)>target: v,f=fs.simplify(m.vertices.astype('f4'),m.faces,target_count=target); m=trimesh.Trimesh(v,f)
    if clip:                                   # drop the loose lead, keep the pack
        y=m.vertices[:,1]; m.update_faces((y[m.faces]<y.min()+clip).all(1)); m.remove_unreferenced_vertices()
    v=m.vertices-m.bounds.mean(0); v=v if rot is None else v@np.array(rot).T; put(n,'elec',v+np.array(c),m.faces)
stl('Remote Control Receiver*/*.stl','receiver',(8,37,-20.5)); 0 and stl('14500*/*.stp','battery',(-46,36,-24),rot=[[0,1,0],[-1,0,0],[0,0,1]],big=True,clip=56); stl('Power Switch*/*.stl','switch',(106,38,-20.5))
json.dump(out,open('../out/cad.json','w'))
bad=0
for n,lo,hi in BB:
    if lo[2]<BZ or hi[2]>-3 or lo[0]<BX0 or hi[0]>BX1 or lo[1]<BY0 or hi[1]>BY1: print('OUTSIDE BASE',n,lo.round(1),hi.round(1)); bad=1
G=[(n,lo,hi) for n,lo,hi in BB if n in('receiver','battery','switch','housing','motor')]
for n,lo,hi in G:
    g=np.stack(np.meshgrid(*[np.linspace(a,b,14) for a,b in zip(lo,hi)],indexing='ij'),-1).reshape(-1,3)
    for s in S:
        if s.get('role')=='deck' or s['t']=='brg': continue
        d=sdf(s,g).min()
        if d<.3: print('touch',n,s['t'],s.get('role'),s.get('name',''),np.round(s.get('c',s.get('a')),0),round(d,1))
r=60*GBX*3.5; print('gearbox 1:%.1f total 1:%.0f'%(GBX,GBX*3.5))
for V in (8,7.4):
    for tl in (2.3,7): t=tl/(GBX*3.5*.5); print(V,'V line load',tl,'motor torque %.3f -> line rpm %.1f'%(t,(MOT['nl']*V/8-MOT['kn']*t)/(GBX*3.5)))
print('rated line torque %.0f, stall %.0f N.mm'%(.49*GBX*3.5*.5,MOT['nl']/MOT['kn']*GBX*3.5*.5), 'json KB',len(json.dumps(out))//1000)
