"""Printable test rig for the screw's ball entry. mm, Z up, screw axis at x=y=0, balls climb at y=-13."""
import numpy as np, trimesh, json
from manifold3d import Manifold as M, Mesh, CrossSection as CS
O='../testpiece/'
ZF,ZE,P=37.,77.,20.                       # ball centre height at feed and at exit, flight pitch
RF,CORE,RD=12.,8.6,13.                    # same as the simulated screw
BOD,BW=24.15,7.; SH=4.4; FLAT=3.6; SNUG=.12   # 609 measures 23.99 x 8.97 x 6.99
WI,WO=4.4,7.4; YE=-89.; SL=.07; GX,GY,GH,GT=4.,-18.,4.5,16.; CZ=2.2              # CZ: where the cone that throws the ball out starts, above ZE
def cyl(r,z0,z1,r2=None,x=0,y=0,n=128): return M.cylinder(z1-z0,r,r if r2 is None else r2,n).translate([x,y,z0])
def box(x0,x1,y0,y1,z0,z1): return M.cube([x1-x0,y1-y0,z1-z0]).translate([x0,y0,z0])
def ball(p,r): return M.sphere(r,24).translate([float(v) for v in p])
def cap(a,b,r): return M.batch_hull([ball(a,r),ball(b,r)])
def poly(p,r): return M.batch_boolean([cap(a,b,r) for a,b in zip(p[:-1],p[1:])],OP)
def yz(pts,x0,x1):                         # prism with a (y,z) outline
    m=M.extrude(CS([pts]),x1-x0); 
    if m.volume()<=0: m=M.extrude(CS([pts[::-1]]),x1-x0)
    return m.transform([[0,0,1,x0],[1,0,0,0],[0,1,0,0]])
from manifold3d import OpType; OP=OpType.Add
def dbar(r,flat,z0,z1): return cyl(r,z0,z1)-box(-20,20,flat,20,z0-1,z1+1)      # D section, flat faces +y
def feed(y): return ZF-4+(-y-13)*SL
def exitz(y): return ZE-4-(-y-19)*4/57
def guides():
    out=[]
    for s in (-1,1):
        a=np.linspace(0,np.pi/2,9)[1:]
        out.append(np.r_[[[s*GX,GY,ZF+GH],[s*4,-16,ZF+GT],[s*4,-16,ZE-6]],np.c_[s*4+0*a,-16-3*(1-np.cos(a)),ZE-6+3*np.sin(a)],[[s*3,-30,exitz(-30)],[s*3,-77,exitz(-77)]]])
        out.append(np.array([[s*3,-15.6,feed(-15.6)],[s*3,-84,feed(-84)]]))
    return out
ST=ZE+15.                     # top of the half-round back wall that carries the top bearing
CB=ZE+11.                     # underside of the cap; bearing sits CB+.5 .. CB+7.5
def cap_():
    c=cyl(21.6,CB,CB+9.2)+cyl(21.6,CB+9.2,CB+9.6,21.2)-cyl(BOD/2,CB-1,CB+7.5)-cyl(9.6,CB,CB+12)-cyl(BOD/2+.4,CB-.01,CB+.4,BOD/2)
    return c-((cyl(19+SNUG,CB-1,ST+.3)-cyl(15-SNUG,CB-2,ST+1))^box(-25,25,-3-SNUG,25,0,200))
def spacer(): return cyl(6.,CB+7.5,CB+10.6)-cyl(4.65,0,200)
def half(r=4.):               # half a ball, flat side down, with a hole for a filament pin
    return (M.sphere(r,96)^(cyl(r-.2,0,.2,r)+cyl(9,.2,9)))-cyl(1.,-1,2.4,n=32)
def body():
    b=M.batch_hull([cyl(5,0,3,x=x,y=y) for x in(-28,28) for y in(-88,16)])+cyl(19,0,28.3)+((cyl(19,0,ST)-cyl(15,-1,ST+1))^box(-20,20,-3,20,0,200))
    for s in (-1,1):
        w=box(*sorted((s*WI,s*WO)),YE-3,-14,0,ZE+5)
        for y0 in (-38,-56,-74):             # windows with 45 degree roofs
            w-=yz([(y0,ZF+8),(y0+14,ZF+8),(y0+14,ZF+18),(y0+7,ZF+25),(y0,ZF+18)],-9,9)
        b+=w
        for y0 in (-90,-46): b+=M.batch_hull([box(*sorted((s*28,s*27.5)),y0,y0+3,0,.5),box(*sorted((s*WO,s*(WO-.5))),y0,y0+3,0,48)])
    b+=box(-WO,WO,YE-3,YE,0,ZE+5)
    f=yz([(-15,feed(-15)-5),(-15,feed(-15)),(YE-.5,feed(YE-.5)),(YE-.5,feed(YE-.5)-5)],-WI-.2,WI+.2)-(box(-2,2,YE,0,ZF-9,ZF+12)^yz([(-14,feed(-14)-2),(-14,feed(-14)+3),(YE,feed(YE)+3),(YE,feed(YE)-2)],-3,3))
    f+=yz([(YE-.5,feed(YE)-1),(YE+7,feed(YE)-1),(YE-.5,feed(YE)+7)],-WI-.2,WI+.2)      # 45 degree kicker under the drop
    e=yz([(-18.4,exitz(-18.4)-3),(-18.4,exitz(-18.4)),(-77,exitz(-77)),(-77,exitz(-77)-3)],-WI-.2,WI+.2)-yz([(-17,exitz(-17)-1.2),(-17,exitz(-17)+3),(-78,exitz(-78)+3),(-78,exitz(-78)-1.2)],-2,2)
    b=M.batch_boolean([b,f,e]+[poly(g,1.) for g in guides()],OP)
    b-=cyl(9.6,10,30)+cyl(BOD/2,21,29)+cyl(BOD/2,27.9,28.31,BOD/2+.4)
    return b-cyl(3.2,10,30,n=32).rotate([-90,0,0]).translate([0,0,ZE+6])      # reach for the lock screw
def screw(RO=13.75,re=.55,dish=.10,rd=14.,cone=.16,up=4.5,land=135.,grow=105.,rs=13.9,topz=10.,turns_down=0):
    """Flight reaches RO and tips inwards; the foot is a shallow bowl, so a lone ball rolls in against the core.
    At the top the flight runs level for `land` degrees while the core widens like a snail shell from CORE to rs and sweeps the ball out."""
    z0=ZF-7.5; zb=ZF-5.5; zt=ZE+up-5; top=ZE+topz; N=96; te=360*(zt-zb)/P
    def prof(d): rf=RO-re; return [(8,1-d*(rf-8)),(rf,1)]+[(rf+re*np.sin(a),1-re+re*np.cos(a)) for a in np.linspace(0,np.pi/2,7)[1:]]+[(RO,-.3),(8,-.3-(RO-8))]
    k=len(prof(0)); A=np.r_[np.linspace(0,te,int(te/360*N)+1),te+np.linspace(0,land,int(land/360*N)+1)[1:]]; V=[]; F=[]; n=len(A)-1
    for a in A:
        d=dish*np.clip((te-a)/60,0,1); z=zb+min(a,te)/360*P; q=np.radians(a); V+=[(r*np.cos(q),r*np.sin(q),z+w) for r,w in prof(d)]
    for i in range(n):
        for j in range(k): a,b=i*k+j,i*k+(j+1)%k; F+=[(a,b,a+k),(b,b+k,a+k)]
    for j in range(1,k-1): F+=[(0,j+1,j),(n*k,n*k+j,n*k+j+1)]
    F=np.array(F); fl=M(Mesh(np.array(V,'f4'),F.astype('u4')))
    if fl.volume()<0: fl=M(Mesh(np.array(V,'f4'),F[:,::-1].astype('u4')))
    assert fl.status().name=='NoError',fl.status()
    fl=fl^box(-20,20,-20,20,z0,200)
    s_=np.linspace(0,land,60); r_=CORE+(rs-CORE)*(lambda x:x*x*(3-2*x))(np.clip(s_/grow,0,1)); w=np.radians(te+s_); snail=M.extrude(CS([[(0.,0.)]+[(float(r*np.cos(q)),float(r*np.sin(q))) for r,q in zip(r_,w)]]),top-zt-.5).translate([0,0,zt+.5])
    if snail.volume()<=0: raise ValueError
    s=cyl(CORE,z0,top-1)+cyl(CORE,top-1,top,CORE-1)+snail+cyl(rd-.4,z0,z0+.4,rd)+(cyl(rd,z0+.4,z0+3)-cyl(CORE-.01,z0+3-cone*(rd-CORE),z0+3.001,rd))+fl
    G1,G2=.22,.42      # clearance per side: guiding ends 8 mm long, relieved middle (0.12 all the way jammed on the real print)
    d=lambda g,a,b,g2=None:M.batch_hull([dbar(SH+g,FLAT+g,a,a+.01),dbar(SH+(g if g2 is None else g2),FLAT+(g if g2 is None else g2),b-.01,b)])
    za,zb_=z0+8,top-9
    s-=d(G1,z0-1,za)+d(G1,za-.01,za+1,G2)+d(G2,za+.99,zb_-1)+d(G2,zb_-1.01,zb_,G1)+d(G1,zb_-.01,top+1)+d(G1+.8,z0-.01,z0+.8,G1)+d(G1,top-.6,top+.01,G1+.6)
    h=lambda r,a,b:cyl(r,a,b,n=32).rotate([-90,0,0]).translate([0,0,ZE+6])    # M2.5x6 lock screw, from +y onto the flat
    return s-h(1.4,0,20)-h(2.6,FLAT+SNUG+2.2,20)
def shaft(R=4.35):
    """Slimmer than the first print (8.7 not 8.8), long tapered ends, and the two long edges on the bed cut back so a flared first layer cannot jam."""
    L0,L1=14.,ZE+32; s=dbar(R,FLAT,L0,L1)^(cyl(R-1,L0,L0+2,R)+cyl(R,L0+2,L1-2)+cyl(R,L1-2,L1,R-1))
    x0=(R*R-FLAT**2)**.5; y1=FLAT-.3; x1=(R*R-y1*y1)**.5; k=lambda q:M.extrude(CS([[(q*(x0-.3),FLAT+.001),(q*(x1+.001),y1),(q*(x1+1),FLAT+1),(q*(x0-.3),FLAT+1)][::q]]),L1).translate([0,0,1])
    return s-k(1)-k(-1)-cyl(1.05,-.5,20,n=32).rotate([-90,0,0]).translate([0,0,ZE+6])
RW=1.9; RE=1.6                # ramp strip: half width (the slot in the printed body is 4.0 wide), half distance between the two edges the ball rolls on
def rampc(y,s1=.27,s2=.16,yb=-37.,y0=-15.,up=0.):
    """height of the ball's centre over the drop-in ramp: s1 on the last step, s2 before it, 8 mm blend; .20 on the last 4 mm so the ball clears the guide posts"""
    y=np.asarray(y,float); d=y0-y; b=y0-yb; t=np.clip((d-b+4)/8,0,1); return feed(y0)+4+up-(s1-.20)*np.clip(d,0,4)+s1*np.minimum(d,b-4)+8*(s1*t+(s2-s1)*t*t/2)+s2*np.maximum(d-b-4,0)
def ramp(split=-50.,**k):
    """Drops into the slot of the body that is already printed. Two pieces, printed on their side, so the running edges are smooth along the way."""
    dip=(16-RE*RE)**.5; ys=np.r_[np.linspace(-15.2,-88.6,140)]; top=lambda y:rampc(y,**k)-dip
    def prof(off): return [(float(y),float(top(y)-off)) for y in ys]
    low=[(-88.6,feed(-88.6)+6.4),(-81.6,feed(-81.6)-.7),(-81.6,feed(-81.6)-1.85),(-15.2,feed(-15.2)-1.85)]      # rests on the slot floor, clears the 45 degree kicker
    m=yz(prof(0)+low,-RW,RW)
    g=M.batch_boolean([M.hull_points(np.array([(x,y,top(y)-z) for y in(a,b) for x,z in((-RE-.3,-.3),(RE+.3,-.3),(-RE+.7,.7),(RE-.7,.7))],float)) for a,b in zip(ys[:-1],ys[1:])],OP); m-=g
    A=m^box(-9,9,split+.1,0,0,200); B=(m^box(-9,9,-100,split-.1,0,200))      # front, rear
    return A,B.translate([0,0,.0])
def washer(): return cyl(6.,28,29.5)-cyl(4.65,20,40)
def keeper(y1=-44.):
    """Hood that drops onto the printed chute: carries its side walls on up to the cap, so a fast screw cannot throw the ball out sideways, and roofs the first part of the way out. Prints upside down."""
    zw=ZE+5; zt=CB-.3; g=.15; k=None
    for q in(-1,1):
        m=box(*sorted((q*WI,q*(WO+g+2.))),y1,-14.3,zw,zt)+box(*sorted((q*(WO+g),q*(WO+g+2.))),y1,-23.,zw-7.,zw+.01)      # strip on the wall, skirt outside it (starts clear of the cap)
        k=m if k is None else k+m
    ck=(cyl(17.2,ZE-3,zt)-cyl(14.7,0,200))^box(-20,20,-20,-3.3,0,200)      # cheeks: close both sides of the screw between the chute and the back wall, where a rocked rig lets the ball out
    ck-=box(-WI,WI,-30,0,0,200)+box(-WO-g,WO+g,-30,-14+g,0,zw); k+=ck      # below the wall tops the cheeks hook behind the walls' ends, so the hood cannot slide off; the cap keeps it down
    k+=yz([(y1,zt),(-23.,zt),(-25.,zt-2.),(y1,zt-2.)],-WI-.1,WI+.1)      # roof, with its front edge sloped so a ball cannot catch on it
    return k
def crank():
    z=CB+10.6; c=M.batch_hull([cyl(9,z,z+7),cyl(6.5,z,z+7,y=-42)])+cyl(6,z+7,z+9,4.5,y=-42)+cyl(4.5,z+9,z+27,y=-42)+cyl(4.5,z+27,z+28,3.5,y=-42)
    return c-dbar(SH+.15,FLAT+.15,z-1,z+20)
def tm(m): g=m.to_mesh(); return trimesh.Trimesh(g.vert_properties[:,:3],g.tri_verts,process=True)
PRINT=dict(body=lambda m:m,screw=lambda m:m.translate([0,0,-(ZF-7.5)]),shaft=lambda m:m.rotate([-90,0,0]).translate([0,0,FLAT]),cap=lambda m:m.rotate([180,0,0]).translate([0,0,CB+9.6]),spacer=lambda m:m.translate([0,0,-CB-7.5]),washer=lambda m:m.translate([0,0,-28]),crank=lambda m:m.translate([0,0,-(CB+10.6)]))
def parts(): return dict(body=body(),screw=screw(),shaft=shaft(),washer=washer(),cap=cap_(),spacer=spacer(),crank=crank())
def brgs(): return [cyl(12,a,a+7)-cyl(4.485,a-1,a+9) for a in (21,CB+.5)]
if __name__=='__main__':
    P_=parts()
    for k,m in P_.items():
        t=tm(PRINT[k](m)); t.export(O+k+'.stl'); print(k,m.status().name,'watertight',t.is_watertight,'pieces',len(m.decompose()),'size',t.extents.round(1),'zmin %.2f'%t.bounds[0,2],'cm3 %.1f'%(t.volume/1000))
    sh=M.batch_boolean([box(0,60,0,12,0,2.),box(0,60,16,28,0,1.)],OP); tm(sh).export(O+'shims.stl')
    h=tm(half()); h.export(O+'ball_half.stl'); print('half ball',h.is_watertight,h.extents.round(2),'solid printed ball %.2f g'%(2*h.volume*.00124)); N=list(P_)+['brg_low','brg_top']; A=list(P_.values())+brgs()
    print('clashes (mm3):',{(a,b):round(v,2) for i,a in enumerate(N) for j,b in enumerate(N) if j>i and (v:=(A[i]^A[j]).volume())>.01} or 'none')
    # the screw turned through a full turn, and a 8 mm ball swept along its ideal path
    print('screw vs body over a turn, max mm3:',max((A[1].rotate([0,0,a])^A[0]).volume() for a in range(0,360,10)),' min gap %.2f'%min(A[1].rotate([0,0,a]).min_gap(A[0],5) for a in range(0,360,30)))
    path=[(0,y,feed(y)+4.0) for y in np.linspace(-80,-13,30)]+[(0,-13,z) for z in np.linspace(ZF,ZE,40)]+[(0,y,exitz(y)+4.0) for y in np.linspace(-20,-76,30)]
    v=[(M.sphere(3.98,48).translate(list(map(float,p)))^A[0]).volume() for p in path]; print('ball vs body along path: max overlap %.3f mm3 at'%max(v),np.round(path[int(np.argmax(v))],1))
