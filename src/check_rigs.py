"""The gate every test print passes before release.py gives it a version number.  python check_rigs.py [cam wheel drive tip]
1. together  - no two parts of a rig may share space, whichever parts they are (gear teeth on different shafts are checked by the turning tests)
2. held in   - every part on a shaft is pushed both ways along it with NO friction. Parts it runs into are pushed along. It must end against something fixed within its limit
3. same file - every part checked here must be in the STL that is released, and the STL may hold nothing unknown
An exception needs a written reason in the rig's table, and is printed every time."""
import sys,itertools,os; from style import *
STEP=.15
def bbhit(a,b,m=.02): return all(a[i]<b[i+3]+m and b[i]<a[i+3]+m for i in range(3))
def together(P,meshing=()):
    B={k:m.bounding_box() for k,m in P.items()}; o=[]
    for a,b in itertools.combinations(P,2):
        if {a,b} in [set(x) for x in meshing] or not bbhit(B[a],B[b]): continue
        v=(P[a]^P[b]).volume()
        if v>.01: o.append('%s and %s overlap by %.2f mm3'%(a,b,v))
    return o
def travel(P,fixed,p,d,limit):      # how far p gets before it is stopped by something fixed; None = never
    d=np.array(d,float); on={p:0.}; base={}
    for t in np.arange(0,limit+STEP*1.5,STEP):
        grew=True
        while grew:
            grew=False
            for a in list(on):
                A=P[a].translate((d*(t-on[a])).tolist()); ba=A.bounding_box()
                for b in P:
                    if b in on or b==a: continue
                    if not bbhit(ba,P[b].bounding_box(),0.): continue
                    v=(A^P[b]).volume(); k=(a,b); base.setdefault(k,v if t==0 else 0.)
                    if v>base[k]+.05:
                        if b in fixed: return t
                        on[b]=max(t-STEP,0.); grew=True
    return None
def held(P,fixed,shafts):      # shafts: (parts, direction, limit mm)
    o=[];info=[]
    for parts,d,limit in shafts:
        Q={k:P[k] for k in list(parts)+[f for f in fixed]}; w=0.
        for p in parts:
            for s in(1,-1):
                t=travel(Q,fixed,p,[s*x for x in d],limit)
                if t is None: o.append('%s slides out (nothing stops it within %.1f mm, direction %s)'%(p,limit,[round(s*float(x),2) for x in d]))
                else: w=max(w,t)
        info.append('%s: most end play %.2f mm'%(parts[0],w))
    return o,info
def same(P,stls,own):      # own: names of parts that must be printed
    V=[]
    for f in stls:
        t=trimesh.load(os.path.dirname(os.path.abspath(__file__))+'/../testpiece/%s.stl'%f)
        if not t.is_watertight: return ['%s.stl is not a closed shape'%f]
        V+=[q.volume for q in t.split()]
    want={k:P[k].volume() for k in own}; o=[]; used=set()
    for k,v in want.items():
        i=[j for j,u in enumerate(V) if abs(u-v)<max(.003*v,.05)]
        if i: used|=set(i)
        else: o.append('%s is not in %s as checked'%(k,'/'.join(stls)))
    return o+['an unknown piece of %.1f mm3 is in %s'%(V[j],'/'.join(stls)) for j in range(len(V)) if j not in used]
def unknown(P,f):
    t=trimesh.load(os.path.dirname(os.path.abspath(__file__))+'/../testpiece/%s.stl'%f); W=[m.volume() for m in P.values()]
    return ['a piece of %.1f mm3 in %s is not one of the checked parts'%(q.volume,f) for q in t.split() if not any(abs(q.volume-w)<max(.003*w,.05) for w in W)]
import trimesh
def rig_cam():
    import cam_rig as c; from cam_rig import N,P,RC,E,PH0,DPH,A
    s1,s2=c.shafts(); T={'long shaft':s1,'thick gear':c.camgear(),'hex 1':c.collar(c.HX),'clip 1':c.clip(c.CL1),**{'cam %d'%(i+1):c.cam(i).translate([i*P,0,0]) for i in range(N)}}
    D={k:c.drvpose(m) for k,m in {'short shaft':s2,'crank':c.crank(),'spacer':c.spacer(),'thin gear':c.drvgear(),'hex 2':c.collar(c.T1+.7),'clip 2':c.clip(c.CL2)}.items()}
    S={'step %d'%(i+1):add(c.step()).translate([i*P,0,float(RC+E*np.sin(np.radians(PH0+DPH*i)))+.01]) for i in range(N)}
    a=np.radians(A); return dict(parts={'frame':c.frame(),**T,**D,**S},fixed=['frame'],shafts=[(list(T),(1,0,0),1.6),(list(D),(np.cos(a),0,-np.sin(a)),1.6)],meshing=[('thick gear','thin gear')],stls=['cam_frame','cam_parts'],
      excuse={},notes=['steps lift out upwards on purpose; more than 3.6 mm of end play would let them fall beside their cams'])
def rig_wheel():
    import wheel_rig as w; D=w.build(); t1=['s1','g1','w1','crank']+(['clip1'] if 'clip1' in D else []); t2=['s2','g2','w2','collar']+(['clip2'] if 'clip2' in D else [])
    return dict(parts=D,fixed=['frame','f1','f2'],shafts=[(t1+['cover'],(0,1,0),2.2),(t2+['cover'],(0,1,0),2.2)],meshing=[('g1','g2')],stls=['wheel_frame','wheel_parts'],excuse={},notes=[])
def rig_drive():
    import drive_rig as d; from drive_rig import XA,XB,ZA,F,AX
    m,st,wd,mp=d.placed(); ring=cyl(11.995,0,7,n=96)-cyl(4.485,-1,8,n=96); br={'bearing A':AX(ring).translate([XA-3.5,0,ZA]),'bearing B':AX(ring).translate([XB-3.5,0,ZA])}; bc={'bearing C':ring.translate([0,0,-1.96])}
    face={'gearbox face':box(F,F+2,-6,6,ZA-6,ZA+6)}
    return dict(parts={'frame':d.frame(),**m,**br,**st,**bc,**wd,**mp,**face},fixed=['frame','gearbox face'],shafts=[(list(m)+list(br),(1,0,0),2.),(list(st)+list(bc),(0,0,1),2.),(list(wd),(0,1,0),2.)],
      meshing=[('g_motor','motor_pinion'),('crown_pinion','crown'),('worm','worm_wheel')],stls=['drive_frame','drive_parts'],excuse={},bought=['bearing A','bearing B','bearing C','gearbox face'],spare=[d.wedge(),d.gwedge(),d.clip()],
      notes=['motor pinion sits on the kit gearbox shaft; its flange hooks behind the big gear, so it is not pushed here'])
def rig_tip():
    import tip_rig as t; P={'stand':t.body,'fork 1':t.forks[0],'fork 2':t.forks[1],'arm 1':t.pose(0,10.),'arm 2':t.pose(1,10.),'dowel 1':t.pins[0],'dowel 2':t.pins[1]}
    return dict(parts=P,fixed=['stand','fork 1','fork 2'],shafts=[(['arm 1'],(0,1,0),2.),(['arm 2'],(0,1,0),2.)],meshing=[],stls=['tip_stand','tip_forks','tip_arms'],bought=['dowel 1','dowel 2'],
      excuse={},notes=['dowels are held by a press fit only: 2.2 mm hole, measured on the fits plate, needs a tool','forks pull out of the stand by hand on purpose'])
def rig_screw():
    import entry_rig as e; P=e.parts(); P['hood']=e.keeper(); P['low bearing'],P['top bearing']=e.brgs()
    return dict(parts=P,fixed=['body','cap'],shafts=[(['hood'],(0,1,0),1.),(['hood'],(0,0,1),1.)],meshing=[],stls=['screw_hood'],bought=[k for k in P if k!='hood'],excuse={},notes=['only the hood is new here; the cap lifts off by hand on purpose'])
RIGS=dict(screw=rig_screw,cam=rig_cam,wheel=rig_wheel,drive=rig_drive,tip=rig_tip)
def selftest():      # the camshaft that slipped out of its frame (cam_parts v4): the gate must refuse it for both reasons
    import cam_rig as c; r=rig_cam(); P=r['parts']; P['cam 6']=c.cam(5).translate([5*c.P,0,0])+c.ax(CS.circle(c.BO,96)-c.dcs(c.EASY),54.,58.4)
    P['long shaft']=c.ax(c.dcs(),-20.9,58.75); a=any('cam 6' in x and 'hex 1' in x for x in together(P)); P.pop('hex 1'); P.pop('clip 1'); P['cam 6']=c.cam(5).translate([5*c.P,0,0])
    h,_=held(P,r['fixed'],[(['long shaft'],(1,0,0),1.6)]); ok=a and any('long shaft' in x for x in h); print('self-test: refuses the old camshaft for its collision: %s, for its loose shaft: %s'%(a,bool(h))); return ok
def check(name,files=True):
    if name=='selftest': return selftest()
    r=RIGS[name](); bad=together(r['parts'],r['meshing']); h,info=held(r['parts'],r['fixed'],r['shafts']); bad+=h
    if files:
        P=dict(r['parts']); own=[k for k in P if k not in r.get('bought',[])]
        for i,m in enumerate(r.get('spare',[])): P['loose part %d'%i]=m; own.append('loose part %d'%i)
        bad+=same(P,r['stls'],own)
    bad=[b for b in bad if not any(k in b for k in r['excuse'])]
    print('%-6s %s'%(name,'PASS' if not bad else 'FAIL'),'| %d parts |'%len(r['parts']),'; '.join(info)); [print('       FAIL:',b) for b in bad]; [print('       note:',n) for n in r['notes']+['excused: %s, because %s'%x for x in r['excuse'].items()]]
    return not bad
if __name__=='__main__':
    from multiprocessing import Pool
    with Pool(3) as p: ok=p.map(check,(sys.argv[1:] or list(RIGS))+['selftest'],chunksize=1)
    sys.exit(0 if all(ok) else 1)
