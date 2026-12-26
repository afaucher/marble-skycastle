"""Test: the castle's lifting wheels 1 and 2 with real 60:60 gears, their C guides and the hand-off between them. Castle coordinates (front = -y).
The frame prints on its back (y = BK), the cover on its front (y = CF). Gears sit outside, behind the frame, so nothing has to bridge."""
import sys,json,struct; from style import *; from gears import spur; from fits import bore,dbar2; from envelope import load
ycyl=lambda x,z,r,y0,y1,n=64:M.cylinder(y1-y0,r,r,n).rotate([-90,0,0]).translate([float(x),float(y0),float(z)])
UX=-72.; C1,C2=44.,104.; BK,FF,CF=7.2,-5.6,-8.2; JR=2.7; B=.2; SLP=.14; YR=5.6
xz_=lambda P,y0,y1:xz(CS([P if sum(P[k][0]*P[(k+1)%len(P)][1]-P[(k+1)%len(P)][0]*P[k][1] for k in range(len(P)))>0 else P[::-1]]),y0,y1)
def sec(cz,a0,a1,R=60.): return xz_([(UX,cz)]+[(UX+R*np.cos(t),cz+R*np.sin(t)) for t in np.radians(np.linspace(a0,a1,max(3,int((a1-a0)/8)+2)))],-40,40)
def ring(cz,prof,a0,a1):      # (r,y) outline swept round a wheel axis, between two angles
    a=sum(prof[k][0]*prof[(k+1)%len(prof)][1]-prof[(k+1)%len(prof)][0]*prof[k][1] for k in range(len(prof))); m=M.revolve(CS([prof if a>0 else prof[::-1]]),160)
    return m.transform([[1,0,0,UX],[0,0,1,0],[0,-1,0,cz]])^sec(cz,a0,a1)
FLOOR=[(33.9,BK),(35.2,BK),(35.2,FF),(33.9,FF)]
TROUGH=[(32.6,BK),(35.2,BK),(35.2,FF),(32.6,FF),(32.6,-3.4),(33.9,-2.1),(33.9,3.4),(32.6,3.4)]      # front lip slopes so it prints; the ball never reaches the slope
RY,RR=2.6,33.7; RL=(16-2.6**2)**.5      # hand-off rails: closer together than the castle's (3.4), so the ball rolls on a 3.0 mm radius and not 2.1; at 2.1 a paddle jams it at friction 0.5
RB=[(RR,BK),(36.6,BK),(36.6,RY),(RR,RY)]; RF=[(RR,CF),(36.6,CF),(36.6,-RY),(RR,-RY)]
gatelead=lambda:lead(10.,27.,36.5,33.9,7,44.)      # the way in closes like a funnel, so the guide's edge cannot pinch a ball against a paddle
def raillead(y0,y1):      # the hand-off rails start low, so a ball rolls onto them whichever way it leans
    return np.array([(UX+q*np.cos(np.radians(a)),y,C2+q*np.sin(np.radians(a))) for a,r0 in((268.8,33.7),(277.,34.7)) for q in(r0,36.6) for y in(y0,y1)])
def lead(a0=243.,a1=231.,r0=34.8,r1=33.9,n=6,cz=104.):      # first stretch of wheel 2's floor: starts below the ball and rises smoothly under it (convex pieces)
    o=[]
    for k in range(n):
        A=[a0+(a1-a0)*j/n for j in(k,k+1)]; Q=[r0+(r1-r0)*j/n for j in(k,k+1)]; o.append(np.array([(UX+r*np.cos(np.radians(a)),y,cz+r*np.sin(np.radians(a))) for a,q in zip(A,Q) for r in(q,q+1.2) for y in(FF,BK)]))
        o+=[np.array([(UX+r*np.cos(np.radians(a)),y,cz+r*np.sin(np.radians(a))) for a,q in zip(A,Q) for r,y in P(q)]) for P in(lambda q:((q-1.3,-3.4),(q+.1,-2.),(q+.1,FF),(q-1.3,FF)),lambda q:((q-1.3,3.4),(q+.1,3.4),(q+.1,BK),(q-1.3,BK)))]      # side lips
    return o
wal=lambda r0:[(r0,BK),(r0+1.3,BK),(r0+1.3,FF),(r0,FF)]; PB=[(32.9,BK),(36.,BK),(36.,4.4),(32.9,4.4)]
def bar(a,b,w,y0,y1): a,b=np.array(a,float),np.array(b,float); d=(b-a)/np.linalg.norm(b-a); n=np.array([-d[1],d[0]])*w/2; return xz_([tuple(map(float,q)) for q in(a+n,a-n,b-n,b+n)],y0,y1)
pol=lambda cz,r,t:(UX+r*np.cos(np.radians(t)),cz+r*np.sin(np.radians(t)))
POST=[pol(C1,38.6,-40),pol(C1,38.6,47),pol(C2,38.6,145),pol(C2,38.6,217)]
def chute(x0,x1,z):      # groove as in the castle's roads; z(x) = ball centre. Floor and back wall stand on the print bed, front side leans 37 degrees
    P=[(-6.4,-.2),(-.55,-4.59),(.55,-4.59),(4.8,-1.4),(4.8,1.5),(BK,1.5),(BK,-5.8),(-1.3,-5.8),(-6.4,-1.95)]
    o=[]; k=[[P[i] for i in q] for q in([3,4,5],[0,1,7,8],[1,2,6,7],[2,3,5,6])]
    return add([M.hull_points(np.array([(x,y,z(x)+w) for x in(x0,x1) for y,w in q])) for q in k])
zin=lambda x:44.5+SLP*(x+35); ze=lambda x:133.-RL-SLP*(x+72); zout=lambda x:ze(x)+RL-.5      # half a millimetre below the rails, so a ball rolls off them and not against a lip
def exitrail(y0,y1,yc0,yc1): return xz_([(-74.,ze(-74)),(-49,ze(-49)),(-49,ze(-49)-4),(-74,ze(-74)-3.4)],y0,y1)+xz_([(-74.,ze(-74)+2.5),(-49,ze(-49)+2.5),(-49,ze(-49)-4),(-74,ze(-74)-3.4)],yc0,yc1)
def linkp(s,y1):      # side wall (s = +1 back, -1 front) that keeps the ball centred on its way out; its first 3 mm flare open so a ball cannot catch on the edge
    Q=[(-82.5,133.5),(-81.8,138),(-79.5,138.47)]; q=[(-80.,127.5),(-79.5,127.5)]; f=lambda x:4.4+max(0,(-79.5-x))*.35
    a=[(x,s*f(x),z) for x,z in Q+q]+[(x,y1,z) for x,z in Q+q]; T=[(-79.5,138.47),(-74.5,139.5),(-72,133),(-72,127.5),(-79.5,127.5)]
    return [np.array(a),np.array([(x,y,z) for x,z in T for y in(s*4.4,y1)])]
link=lambda s,y1:add([M.hull_points(q) for q in linkp(s,y1)])
def frame():
    m=add([ring(C1,TROUGH,-60,-8),ring(C1,TROUGH,26.8,69),ring(C1,RB,68.9,86),ring(C1,PB,-8.1,27.),ring(C2,TROUGH,111,231),ring(C2,RB,242.9,269),ring(C2,PB,230.9,243.1),ring(C2,RB,94,111.1)])
    m+=add([M.hull_points(q) for q in lead()+gatelead()+[raillead(RY,BK)]])
    m-=box(-46,-30,-4.4,4.4,39.6,49.9)      # the way in
    m+=box(-45.6,-34.,4.4,BK,37.,56.)+box(-46.4,-34.2,3.6,BK,36.4,39.6)
    m+=chute(-38.3,3.,zin)+exitrail(RY,BK,4.4,BK)+link(1,BK)+chute(-49.,-22.,zout)
    y=(4.4,BK); m+=bar((UX,4),(UX,131),6,*y)+bar((-104,6.5),(-40,6.5),5,*y)+bar((-55,8),pol(C1,34.5,-58),5,*y)
    for cz,t in((C1,-40),(C1,47),(C2,145),(C2,217)): m+=bar((UX,cz),pol(cz,38.6,t),4.5,*y)
    m+=bar((-42,7),(-8,43.2),4.5,*y)+bar((UX,C2),(-36,zout(-36)-5),4.5,*y)
    m+=add([ycyl(x,z,3.7,FF,BK,40) for x,z in POST])+add([ycyl(UX,z,6.,3.4,BK,64) for z in(C1,C2)])
    m-=add([ycyl(x,z,2.12,FF-1,FF+5,32) for x,z in POST])+add([ycyl(UX,z,JR,-30,30,64) for z in(C1,C2)])
    m-=add([(ycyl(UX,c,32.55,4.,YR,160)-ycyl(UX,c,25.,0,9,160))^sec(c,p,q) for c,p,q in((C1,-62.,-26.),(C1,30.,95.),(C2,114.,275.))])      # the arms step back where a leaning ball passes
    return m
def cover():
    y=(CF,FF); m=bar((UX,4),(UX,131),6,*y)+bar((-104,6.5),(-40,6.5),5,*y)+link(-1,CF)+exitrail(CF,-RY,CF,-4.4)
    m+=ring(C1,RF,69.3,86)+ring(C1,[(RR,CF),(37.6,CF),(37.6,FF),(RR,FF)],69.3,91)+ring(C2,RF,243.4,269)+ring(C2,RF,94,110.7)+M.hull_points(raillead(CF,-RY))
    m+=box(-45.6,-38.6,CF,-4.4,37.,56.)-box(-48,-30,FF-.0,0,49.2,60)-ycyl(UX,C1,38.2,FF-.01,0,128)+box(-45.6,-41,CF,-4.4,40,48)+box(-46.4,-40.8,CF,-3.6,36.6,39.6)
    m+=add([bar((UX,cz),pol(cz,38.6,t),4.5,*y) for cz,t in((C1,-40),(C1,47),(C2,145),(C2,217))])+bar((UX,C1),(-44,C1+4),4.5,*y)
    m+=add([ycyl(x,z,4.2,CF,FF,40)+ycyl(x,z,2.,FF-.1,FF+3.7,32)+M.cylinder(.6,2.,1.5,32).rotate([-90,0,0]).translate([x,FF+3.7,z]) for x,z in POST])
    m+=add([ycyl(UX,z,6.,CF,-HB,64) for z in(C1,C2)]); m-=add([ycyl(UX,z,JR,-30,30,64) for z in(C1,C2)]); return m
# wheels: the castle's rim, lips and paddles; paddles run the full width so the wheel prints flat
import os; AHEAD=float(os.environ.get('AHEAD',2.)); TIP=float(os.environ.get('TIP',29.4)); TIP1=float(os.environ.get('TIP1',31.96))
GY=8.5      # front face of the gears
G=None; HW=1.9; HB=2.3      # wheels 3.8 mm thick pass 0.7 mm clear of the rails; HB = where the cover's bearings end
def paddles(i):
    global G
    if G is None: G=load()
    o=[]
    for k in(range(144,153) if i==0 else range(163,172)):
        w=G[k]['W0']; P=np.unique(w[:,[0,2]].round(4),axis=0); o.append(M.hull_points(np.array([(x,y,z) for x,z in P for y in(-HW,HW)])))
    m=add(o); m=m-(ycyl(UX,(C1,C2)[i],60,-5,5,128)-ycyl(UX,(C1,C2)[i],(TIP1,TIP)[i],-6,6,160))
    return m if i==0 else turn(m,C2,-AHEAD)
GRIP=.15      # measured on the fits plate: slides on with a friction fit
def key(cz,g,y0,y1,ang): return bore(2.5,4.,g,y1-y0).rotate([-90,0,0]).rotate([0,-float(ang),0]).translate([UX,y0,cz])      # flats face along direction ang (0 = +x)
def wheel(i):
    cz=(C1,C2)[i]; rim=ring_full(cz,[(22.6,-HW),(25.4,-HW),(25.4,HW),(22.6,HW)]); d=(90,-90)[i]
    sp=add([bar(pol(cz,4,d+a),pol(cz,23.2,d+a),2.4,-HW,.6) for a in range(0,360,72)])      # spokes and hub start on the bed (front face)
    return rim+paddles(i)+sp+ycyl(UX,cz,5.5,-HW,3,64)-key(cz,GRIP,-9,9,d)-dot(cz,d,3.8+0.)
def dot(cz,d,r): x,z=pol(cz,r+.3,d); return ycyl(x,z,.8,-9,-1.3,16)      # little dimple on the front face beside one flat
def ring_full(cz,p): return M.revolve(CS([p[::-1]] if sum(p[k][0]*p[(k+1)%len(p)][1]-p[(k+1)%len(p)][0]*p[k][1] for k in range(len(p)))<0 else [p]),160).transform([[1,0,0,UX],[0,0,1,0],[0,-1,0,cz]])
def gear(i):
    cz=(C1,C2)[i]; d=(90,-90)[i]; g=spur(60,1.,5.,B).rotate([-90,0,0]).rotate([0,3. if i==0 else 0.,0])      # profile has a gap on its +y = down after turning
    g=g.translate([UX,GY,cz]) ; web=ycyl(UX,cz,27.2,0,30,96)-ycyl(UX,cz,5.6,0,30,64)-add([bar(pol(cz,4,d+a),pol(cz,28,d+a),3.,GY,GY+2.6) for a in range(0,360,72)])
    return g-web-key(cz,GRIP,0,30,d)-ycyl(*pol(cz,28.,d),.7,GY+4.2,20,16)
def shaft(i):
    cz=(C1,C2)[i]; d=(90,-90)[i]; n=16.3-(-14.45,-13.45)[i]; s=dbar2(2.5,4.,n+3.8)-box(1.7,9,-9,9,n-.07,n+1.83)-box(-9,-1.7,-9,9,n-.07,n+1.83); s=s+(box(-5,5,-2,2,0,2.6)); s=s.rotate([90,0,0])      # along -y from its head
    return s.rotate([0,-float(d),0]).translate([UX,16.3,cz])
def clip_(i):      # snap clip in front of the crank / collar, so nothing is held by friction alone
    from drive_rig import clip
    cz=(C1,C2)[i]; d=(90,-90)[i]; return clip().rotate([90,0,0]).rotate([0,-float(d),0]).translate([UX,(-14.45,-13.45)[i],cz])
def collar(): return ycyl(UX,C2,5.,-13.4,-8.6,64)-key(C2,GRIP,-20,0,-90)
def crank():
    return (ycyl(UX,C1,5.5,-14.8,-9.,64)+bar((UX,C1),(UX,C1+22),7,-12.,-9.)+ycyl(UX,C1+22,3.5,-12.,-9.,40)+ycyl(UX,C1+22,3.,-26,-9.,40)-key(C1,GRIP,-20,0,90)).translate([0,.4,0])      # sits .4 from the cover, like the collar
def foot(x): return box(x-2,x+2,-32,30,0,3.9)+box(x-2,x+2,CF-4,BK+4,0,8.6)-box(x-3,x+3,4.4-.15,BK+.15,3.9,20)-box(x-3,x+3,CF-.15,FF+.15,3.9,20)
FX=(-98.,-46.)
def flat(m): b=m.bounding_box(); return m.translate([-b[0],-b[1],-b[2]])
turn=lambda m,cz,a:m.translate([-UX,0,-cz]).rotate([0,-float(a),0]).translate([UX,0,cz])      # +a = counter-clockwise seen from the front
def build():
    F=frame(); F=add([q for q in F.decompose() if q.volume()>5]); K=cover(); K=add([q for q in K.decompose() if q.volume()>5])
    return dict(frame=F,cover=K,w1=wheel(0),w2=wheel(1),g1=gear(0),g2=gear(1),s1=shaft(0),s2=shaft(1),collar=collar(),crank=crank(),clip1=clip_(0),clip2=clip_(1),f1=foot(FX[0]),f2=foot(FX[1]))
if __name__=='__main__':
    D=build()
    for n,m in D.items(): print(n,'pieces',[round(q.volume()) for q in m.decompose()][:4],'cm3 %.1f'%(m.volume()/1000),np.round(m.bounding_box(),1).tolist())
    import itertools
    L=list(D)
    for a,b in itertools.combinations(L,2):
        v=(D[a]^D[b]).volume()
        if v>1e-3: print('overlap',a,b,round(v,3),np.round((D[a]^D[b]).bounding_box(),1).tolist())
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; f,ax=plt.subplots(1,4,figsize=(40,17))
    for a,y in zip(ax,(6.,0.,-4.8,10.)):
        for (n,m),c in zip(D.items(),('k','m','teal','teal','orange','orange','b','b','r','r','g','g')):
            for p in m.translate([0,-y,0]).transform([[1,0,0,0],[0,0,1,0],[0,-1,0,0]]).slice(0.).to_polygons(): p=np.vstack([p,p[:1]]); a.plot(p[:,0],p[:,1],c)
        a.set_aspect('equal'); a.set_title(str(y)); a.grid(alpha=.4)
    f.tight_layout(); f.savefig('../out/w_c.png',dpi=48)
