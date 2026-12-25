import json,os,base64,split
from style import *
p=open('real_page.html').read(); C=json.load(open('../style/castle.json')); g=json.load(open('../out/gaps.json')) if os.path.exists('../out/gaps.json') else []
OFF=dict(back=1,frame=.45,middle=0,front=-1)       # which way each printed part moves when the page pulls them apart
O=[]; ld=split.load(('tray','lid')); mt={q['n']:q['m'] for q in C['parts']}
def put(n,mat,m,o):
    if m.is_empty(): return
    k=m.to_mesh(); v=np.asarray(k.vert_properties)[:,:3]; f=np.asarray(k.tri_verts); O.append(dict(n=n,m=mat,g=o,v=base64.b64encode(np.round(v*100).astype('<i2').tobytes()).decode(),f=base64.b64encode(f.astype('<u4').tobytes()).decode()))
for n,m in ld.items():
    if mt[n]=='leaf':
        q=m.decompose(); [put(n,'leaf',add([t for t in q if (t.bounding_box()[1]+t.bounding_box()[4]>0)==s]),o) for s,o in((True,1),(False,0))]; continue
    if n=='corbels':      # the 0.2 mm steps are just print layers: draw the slope they make
        import fast_simplification as fs
        for w,o in OFF.items():
            c=split.cut(m,w)
            if c.is_empty(): continue
            t=tm(c); t=trimesh.Trimesh(t.vertices,t.faces); 
            trimesh.smoothing.filter_laplacian(t,lamb=.5,iterations=8,volume_constraint=False); v,f=fs.simplify(t.vertices.astype('f4'),t.faces.astype('i4'),target_reduction=.6)
            O.append(dict(n=n,m=mt[n],g=o,v=base64.b64encode(np.round(v*100).astype('<i2').tobytes()).decode(),f=base64.b64encode(np.asarray(f).astype('<u4').tobytes()).decode()))
        continue
    for w,o in OFF.items(): put(n,mt[n],split.cut(m,w),o)
O+=[q for q in C['parts'] if q['n'] in('tray','lid','dowels')]+[dict(q,g=.72) for q in C['parts'] if q['n']=='forks']+[q for q in C['parts'] if q['n'] in('cramps','screw ring')]
for k,v in(('__MACH__',open('../out/mach.json').read()),('__CAST__',json.dumps(O,separators=(',',':'))),('__GAP__',json.dumps([q for q in g if q['a']!='Rolling balls'])),('__SIM__',open('../sim/clip.json').read())): p=p.replace(k,v)
open('../style/real.html','w').write(p); print('page MB',len(p)/1e6)
