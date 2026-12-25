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
def body():
    b=M.batch_hull([cyl(5,0,3,x=x,y=y) for x in(-28,28) for y in(-88,14)])+cyl(16.5,0,28.3)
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
    b-=cyl(BOD/2,-1,BW+.2)+cyl(BOD/2,BW+.2,BW+.2+BOD/2-9.6,9.6)+cyl(9.6,0,30)+cyl(BOD/2,21,29)
    return b-cyl(BOD/2+.4,-.01,.4,BOD/2)
def screw():
    z0=ZF-7.5; zb=ZF-5.5; zt=ZE-1.5; top=ZE+10
    pr=[(8,1),(12,1)]+[(12+np.sin(a),np.cos(a)) for a in np.linspace(0,np.pi/2,7)[1:]]+[(13,-.3),(8,-5.3)]; k=len(pr)
    n=int(round((zt-zb)/P*96)); V=[]; F=[]
    for i in range(n+1):
        a=2*np.pi*i*(zt-zb)/P/n; V+=[(r*np.cos(a),r*np.sin(a),zb+(zt-zb)*i/n+z) for r,z in pr]
    for i in range(n):
        for j in range(k): a,b=i*k+j,i*k+(j+1)%k; F+=[(a,b,a+k),(b,b+k,a+k)]
    for j in range(1,k-1): F+=[(0,j+1,j),(n*k,n*k+j,n*k+j+1)]
    F=np.array(F); fl=M(Mesh(np.array(V,'f4'),F.astype('u4')))
    if fl.volume()<0: fl=M(Mesh(np.array(V,'f4'),F[:,::-1].astype('u4')))
    assert fl.status().name=='NoError',fl.status()
    fl=fl^box(-20,20,-20,20,z0,200)
    s=cyl(CORE,z0,top-1)+cyl(CORE,top-1,top,CORE-1)+cyl(CORE,ZE+CZ,ZE+CZ+4.4,13)+cyl(13,ZE+CZ+4.4,top)+cyl(RD-.4,z0,z0+.4,RD)+cyl(RD,z0+.4,z0+3)+fl
    s-=dbar(SH+SNUG,FLAT+SNUG,z0-1,top+1)+cyl(SH+SNUG+.5,z0-.01,z0+.5,SH+SNUG)
    h=lambda r,a,b:cyl(r,a,b,n=32).rotate([-90,0,0]).translate([0,0,ZE+6])    # M2.5x6 lock screw, from +y onto the flat
    return s-h(1.4,0,20)-h(2.6,FLAT+SNUG+2.2,20)
def shaft():
    L0,L1=1.,ZE+22; s=dbar(SH,FLAT,L0,L1)
    s=s^(cyl(SH-.6,L0,L0+.6,SH)+cyl(SH,L0+.6,L1-.6)+cyl(SH,L1-.6,L1,SH-.6))
    return s-cyl(1.05,-.5,20,n=32).rotate([-90,0,0]).translate([0,0,ZE+6])
def washer(): return cyl(6.,28,29.5)-cyl(4.65,20,40)
def crank():
    z=ZE+10.3; c=M.batch_hull([cyl(9,z,z+7),cyl(6.5,z,z+7,y=-42)])+cyl(6,z+7,z+9,4.5,y=-42)+cyl(4.5,z+9,z+27,y=-42)+cyl(4.5,z+27,z+28,3.5,y=-42)
    return c-dbar(SH+.15,FLAT+.15,z-1,z+20)
def tm(m): g=m.to_mesh(); return trimesh.Trimesh(g.vert_properties[:,:3],g.tri_verts,process=True)
PRINT=dict(body=lambda m:m,screw=lambda m:m.translate([0,0,-(ZF-7.5)]),shaft=lambda m:m.rotate([-90,0,0]).translate([0,0,FLAT]),washer=lambda m:m.translate([0,0,-28]),crank=lambda m:m.translate([0,0,-(ZE+10.3)]))
def parts(): return dict(body=body(),screw=screw(),shaft=shaft(),washer=washer(),crank=crank())
def brgs(): return [cyl(12,a,a+7)-cyl(4.485,a-1,a+9) for a in (.2,21)]
if __name__=='__main__':
    P_=parts()
    for k,m in P_.items():
        t=tm(PRINT[k](m)); t.export(O+k+'.stl'); print(k,m.status().name,'watertight',t.is_watertight,'pieces',len(m.decompose()),'size',t.extents.round(1),'zmin %.2f'%t.bounds[0,2],'cm3 %.1f'%(t.volume/1000))
    sh=M.batch_boolean([box(0,60,0,12,0,2.),box(0,60,16,28,0,1.)],OP); tm(sh).export(O+'shims.stl')
    N=list(P_)+['brg_low','brg_up']; A=list(P_.values())+brgs()
    print('clashes (mm3):',{(a,b):round(v,2) for i,a in enumerate(N) for j,b in enumerate(N) if j>i and (v:=(A[i]^A[j]).volume())>.01} or 'none')
    # the screw turned through a full turn, and a 8 mm ball swept along its ideal path
    print('screw vs body over a turn, max mm3:',max((A[1].rotate([0,0,a])^A[0]).volume() for a in range(0,360,10)),' min gap %.2f'%min(A[1].rotate([0,0,a]).min_gap(A[0],5) for a in range(0,360,30)))
    path=[(0,y,feed(y)+4.0) for y in np.linspace(-80,-13,30)]+[(0,-13,z) for z in np.linspace(ZF,ZE,40)]+[(0,y,exitz(y)+4.0) for y in np.linspace(-20,-76,30)]
    v=[(M.sphere(3.98,48).translate(list(map(float,p)))^A[0]).volume() for p in path]; print('ball vs body along path: max overlap %.3f mm3 at'%max(v),np.round(path[int(np.argmax(v))],1))
