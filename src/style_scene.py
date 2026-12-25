from style import *
import fast_simplification as fs, time
g=np.random.default_rng(3); P=[]; t0=time.time()
def put(name,col,m,tol=0,**k):
    t=tm(m) if isinstance(m,M) else m; V,F=t.vertices,t.faces
    if tol: V,F=fs.simplify(V.astype('f4'),F.astype('i4'),target_reduction=tol)
    P.append(dict(n=name,c=col,v=base64.b64encode((np.asarray(V)*100).round().astype('<i2').tobytes()).decode(),f=base64.b64encode(np.asarray(F).astype('<u4').tobytes()).decode(),**k)); print(name,len(F),'%.0fs'%(time.time()-t0),flush=True)
ST,ST2,RK,RF,GR,OR='#e2d8c4','#d6cab3','#a88f78','#3f6675','#5f7d3a','#e8781e'
# central peak: the screw climbs inside a cleft in the cliff, the castle sits on top
bore=cyl(18.6,-9,400,n=96)
ck=rock(33,0,112,11,flare=.22,waist=.1)+rock(5.5,0,60,71).translate([-41,8,0])+rock(5,0,74,72).translate([39,10,0])+rock(12,0,84,5).translate([-29,13,0])+rock(12,0,66,6).translate([28,17,0])+rock(10,0,42,8).translate([-27,-16,0])+rock(12,0,97,9).translate([10,29,0])
cleft=box(-11.5,11.5,-60,0,3,96)+xz(lancet(11.5,95.9,95),-60,0)
ck-=bore+cleft; put('peak',RK,ck,.45)
kz0,kz1=108,166; keep=cyl(23.5,kz0,kz1,n=96)-add(round_bricks(23.5,kz0,kz1-2,2.6,2.0)); O=[]; D=[]
for i in range(8):
    an=-90+45*i
    if i in(2,6): continue                       # bridges leave here
    a=5.6; z1=152; o=M.extrude(lancet(a,z1-rise(a),124),60).rotate([90,0,90]).rotate([0,0,an]); O.append(o)
    ring=(M.extrude(lancet(a,z1-rise(a),124,grow=RING),24.2)-M.extrude(lancet(a,z1-rise(a),120),60)); hood=(M.extrude(lancet(a,z1-rise(a),z1-rise(a),grow=RING+HOOD),24.7)-M.extrude(lancet(a,z1-rise(a),120,grow=RING-.05),60))
    D.append((ring+hood).rotate([90,0,90]).rotate([0,0,an])-cyl(22.5,0,400,n=96))
GP=[(0,143.),(180,113.)]                         # bridge gates: angle, deck floor
for an,pz in GP:
    a=6.4; zs=pz+17-rise(a); O.append(M.extrude(lancet(a,zs,pz),60).rotate([90,0,90]).rotate([0,0,an])); D.append((M.extrude(lancet(a,zs,pz,grow=RING),24.3)-M.extrude(lancet(a,zs,pz-1),60)).rotate([90,0,90]).rotate([0,0,an])-cyl(22.5,0,400,n=96))
keep=keep-add(O)+add(D)
keep+=cyl(23.5,kz1-5,kz1-2.4,26,n=96)+cyl(26,kz1-2.4,kz1,n=96)+add([M.batch_hull([box(23,23.6,-.8,.8,kz1-8,kz1-5),box(23,25.8,-.8,.8,kz1-2.6,kz1-2.4)]).rotate([0,0,360*i/30]) for i in range(30)])
keep+=(add([box(24,26,-1.9,1.9,kz1-.2,kz1+2.8).rotate([0,0,360*i/24]) for i in range(24)])^cyl(26,0,999,n=96)); keep-=bore
kr=cyl(23,kz1-.1,kz1+44,.2,n=72)-add([cyl(30,z,z+.5,n=72)-cyl(23*(1-(z-kz1)/44)-.45,z-1,z+1,n=72) for z in np.arange(kz1+2,kz1+38,2.2)]); kr-=cyl(17,kz1-5,kz1+1,n=48)
S=[keep]; R=[kr+cyl(.8,kz1+40,kz1+50,n=12)]
def tw(x,y,*a,**k):
    s,r=turret(*a,**k); s=s.translate([x,y,0])-bore; S.append(s-add([box(20,60,-7,7,141,164),box(-60,-20,-7,7,111,134)])); r is None or R.append(r.translate([x,y,0]))
w=lambda z0,z1,an:[(z,5.,an+d) for z in np.arange(z0,z1,13) for d in(-35,35)]
tw(-19,-21,7.5,106,150,24,corbel=7,win=w(116,142,-130)); tw(20,-19,6.,118,178,22,corbel=6,win=w(128,168,-45)); tw(13,24,8.5,104,196,30,corbel=7,win=w(116,186,60)); tw(-21,17,6.5,112,184,24,corbel=6,win=w(124,176,140)); tw(-9,-27,3.6,124,158,15,corbel=4)
put('keep',ST,add(S),0); put('keep roofs',RF,add(R),0)
# side peaks with gatehouses that the marble runs pass through
def peak(name,x,y,z,pz,sd,h):
    r=rock(20.5,0,z,sd,waist=.27,flare=.5)+rock(8.5,0,z*.72,sd+1).translate([12,15,0])+rock(9,0,z*.5,sd+2).translate([-13,-14,0])+rock(8,0,z*.33,sd+3).translate([17,-13,0])+rock(5,0,z*.6,sd+4).translate([-17,9,0])+rock(4.5,0,z*.42,sd+5).translate([2,-21,0]); put(name,RK,r.translate([x,y,0]),.45)
    s=gate(11.5,z-6,h,pz); q=[s]; t=[]
    for tx,ty,*a in((-12,12,5.,z-2,h+15,18),(12,-12,4.2,z+8,h+9,16),(12,13,6.,z-8,h-8,17)):
        u,v=turret(*a,corbel=4.,win=[(a[1]+8+i*11,4.5,np.degrees(np.arctan2(ty,tx))) for i in range(2)]); q.append(u.translate([tx,ty,0])-box(-40,40,-6.4,6.4,pz,pz+15)); t.append(v.translate([tx,ty,0]))
    put(name+' castle',ST2,add(q).translate([x,y,0]),0); put(name+' roofs',RF,add(t).translate([x,y,0]),0)
peak('right',104,4,130,138.4,31,176); peak('left',-100,-2,98,108.9,41,146)
B=[]
b1=bridge(72.,143.,.06,2,(84,),ends=(1,1)).translate([22,0,0]).rotate([0,0,2]); b2=bridge(70.,113.,.06,2,(50,),ends=(1,1)).rotate([0,0,180.5]).translate([-22,0,0])
put('upper bridge',ST,b1); put('left bridge',ST,b2)
put('needles',RK,(rock(9,0,92,51,flare=.5,waist=.1)+rock(6,0,58,52).translate([8,6,0])).translate([58,1,0])+(rock(9.5,0,60,53,flare=.5,waist=.1)+rock(6,0,36,54).translate([-8,-6,0])).translate([-57,-1,0]),.4)
# viaduct that wraps the front of the peak
Rv=50.; Lv=np.radians(150)*Rv; path=lambda V:np.c_[(Rv+V[:,1]*-1)*np.cos(np.radians(195)+V[:,0]/Rv),(Rv-V[:,1])*np.sin(np.radians(195)+V[:,0]/Rv),V[:,2]]
b3=bridge(Lv,58.,.06,4,(0,),path=lambda V:np.c_[(Rv-V[:,1])*np.cos(np.radians(195)+V[:,0]/Rv),(Rv-V[:,1])*np.sin(np.radians(195)+V[:,0]/Rv),V[:,2]])
put('viaduct',ST,b3)
put('screw',OR,screw(),.3)
tr=[bush(x,y,z,s,g) for x,y,z,s in[(-30,14,83,3.2),(-34,8,83,2.4),(-25,20,83,2.6),(29,19,65,3),(33,14,65,2.2),(-28,-17,41,2.8),(12,36,96,2.6),(4,36,96,2.2),(116,20,93,3),(121,15,93,2.4),(90,-11,64,2.8),(122,-10,42,2.8),(-88,14,70,3),(-83,18,70,2.3),(-114,-17,48,3.2),(-117,7,58,2.4),(-98,-23,40,2.2),(87,13,77,2.6),(106,-17,54,2.4),(-41,8,59,2.8),(39,10,73,2.6),(60,-5,91,1.6),(-60,4,59,1.8),(-20,-32,0,4),(24,-30,0,3.4),(-70,-26,0,4.2),(-62,-22,0,3),(74,-24,0,4),(82,-20,0,3),(130,-20,0,3.6),(-128,-14,0,3.6),(56,-22,0,2.6),(-84,-16,32,2.8),(66,8,57,2.2),(-66,-7,35,2.2),(122,2,129,2.2),(-118,4,97,2.2),(-116,-9,97,1.8),(28,-6,111,2),(-28,3,111,1.8)]]
put('trees',GR,add(tr))
put('base','#b9a58f',M.batch_hull([cyl(34,-7,0,x=x,y=y,n=64) for x in(-96,96) for y in(-24,12)]))
bl=[(22+q,.035*q,143-.06*q+4.5) for q in(20,50)]+[(-22-q,0,113-.06*q+4.5) for q in(30,)]+[(*path(np.array([[q,0,0.]]))[0][:2],58-.06*q+4.5) for q in(18,48,108)]+[(0,-13,z) for z in(72,92,132)]
put('balls','#cfd6dc',add([M.sphere(4,32).translate(list(map(float,p))) for p in bl]),metal=1)
os.makedirs('../style',exist_ok=True); json.dump(P,open('../style/scene.json','w')); print('MB',os.path.getsize('../style/scene.json')/1e6)

t=tm(sample()); t.export('../style/arch_brick_sample.stl'); n=t.face_normals; c=t.triangles_center; bad=(n[:,2]<-np.cos(np.radians(43)))&(c[:,2]>.05); a=t.area_faces
print('sample',t.is_watertight,len(t.split()),t.extents.round(1),'%.1f cm3'%(t.volume/1000),'too-flat undersides %.1f mm2'%a[bad].sum(),'largest z',np.unique(c[bad][:,2].round(0))[:20])
