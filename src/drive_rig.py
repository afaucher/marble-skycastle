"""Base drive test: motor pinion - main shaft - crown wheel (screw) and worm - wheel drive, with real teeth.
Castle coordinates and centre distances (worm 15, crown 6, motor 21.6); the stations along the main shaft are moved together to save plastic.
The frame hangs everything under one plate, like the lid, and prints upside down with that plate on the bed.
All geometry here is our own; the gearbox CAD is only read for checking (drive_check.py), never exported."""
from style import *; from gears import spur,worm; import mesh_sim as ms, gears
B=.2; BW=.28; ZA=-18.; TOP=6.; XW=-53.; XA=-28.; XB=28.5; XP=18.; F=42.3; YM=21.6      # F = front face of the gearbox (castle 67)
GX0,GX1=F-8.1,F-3.1                      # motor gears sit at the very end of the kit's shaft
OR,OAF=2.65,3.60                         # kit output shaft: round 5.3 with two flats, measured
AX=lambda m:m.rotate([0,90,0])           # +z -> +x
def bore(L,g=.12,r=2.5,af=4.): return cyl(r+g,-1,L+1,n=64)^box(-20,20,-af/2-g,af/2+g,-2,L+2)
GRIP,EASY=.15,.20; SEAT,SADDLE,POST=12.08,12.12,4.46      # measured on the fits plate: friction fit, free, bearing seat (1 dot), wedged saddle, post through a bearing
def drilled(f):      # shaft hole at its measured size: 3 mm of grip at each end, free between
    def g(*a):
        m=f(*a); b=m.bounding_box(); L=b[5]; k=box(-9,9,-9,9,b[2]-1,b[2]+3)+box(-9,9,-9,9,L-3,L+1)
        return m-bore(L,GRIP) if L<7.5 else m-(bore(L,GRIP)^k)-(bore(L,EASY)-k)
    return g
def bar(L,notch=(),head=2.):             # 5 mm shaft with two flats, lying on a flat; T head at 0, clip notches (start positions)
    m=(cyl(2.5,0,L,n=64)^box(-20,20,-2,2,-1,L+1))+box(-4.5,4.5,-2,2,0,head)
    for z in notch: m-=box(1.7,9,-9,9,z,z+1.9)+box(-9,-1.7,-9,9,z,z+1.9)
    return m
def clip():      # C-clip: snaps over the 3.4 x 4 notch. Lips reach 0.15 mm a side past the notch; slits beside the seat make the arms long enough to bend (about 2% strain)
    c=cyl(4.4,0,1.76,n=64)-box(-1.78,1.78,-2.08,2.14,-1,3)-box(-1.78,-1.2,-3.05,0,-1,3)-box(1.2,1.78,-3.05,0,-1,3)
    return c-M.extrude(CS([[(-1.55,2.0),(1.55,2.0),(1.55,2.75),(2.7,5.),(-2.7,5.),(-1.55,2.75)]]),4.).translate([0,0,-1])
def pa30(f,*a):                          # worm pair cut with 30 degree flanks: the thread's underside prints without drooping
    old=gears.PA; gears.PA=np.radians(30)
    try: return f(*a)
    finally: gears.PA=old
def worm_(b=BW): return pa30(worm,6.,1.,20.,b)^cyl(6.7,-1,99)
def wheel_(b=BW): return pa30(spur,18,1.,7.,b,0,ms.WH,.7)
# ---- main shaft parts, each built standing on its print face (z=0)
@drilled
def g_motor():  return spur(42,.8,5.,B)+cyl(6.,4.99,GX0-(XB+3.5)+4.95,n=64)-bore(9)-add([cyl(3.6,-1,9,x=11*np.cos(a),y=11*np.sin(a),n=40) for a in np.arange(6)*np.pi/3])
@drilled
def pinion_shaft_part():                 # crown pinion with the sleeve that fills bearing B; printed pinion down
    m=spur(12,1.,7.,B)+cyl(5.8,6.99,XB-3.5-(XP+3.5)+6.95,n=64)+cyl(POST,6.99,XB+3.35-(XP-3.5),n=96); return m-bore(20)
@drilled
def worm_part():                         # worm, plain neck, sleeve that fills bearing A
    L=20.; n1=XA-3.5-(XW-10)-.05; n2=XA+3.4-(XW-10); return worm_()+cyl(5.8,L-.01,n1,n=64)+cyl(POST,L-.01,n2,n=96)-bore(n2)
@drilled
def crank(R=17.): return M.hull(cyl(6.,0,4.,n=48)+cyl(4.,0,4.,x=0,y=R,n=48))+cyl(3.,3.99,13.,y=R,n=48)-bore(5)
def motor_pinion():                      # flange behind the teeth runs past the big gear, so the pinion cannot walk off
    return cyl(7.6,0,1.2,n=64)+spur(12,.8,6.2,B)-bore(7,.12,OR,OAF)
# ---- upright screw stub
@drilled
def crownwheel():                        # printed teeth up; here z=0 is its flat back, teeth at +3.1
    c=ms.crownwheel().rotate([180,0,0]).translate([0,0,3.1]); hub=cyl(15.2,0,2.,n=96)-add([cyl(3.6,-1,9,x=10.2*np.cos(a),y=10.2*np.sin(a),n=40) for a in np.arange(6)*np.pi/3]); return (c+hub+cyl(5.,0,3.1,n=48))-bore(4)
@drilled
def sleeve(): h=6.9; return cyl(12.5,0,1.6,n=96)+cyl(6.,0,h,n=64)+cyl(POST,h-.01,h+6.85,n=96)-bore(h+7)
@drilled
def pointer(): return M.hull(cyl(6.,0,2.2,n=48)+cyl(1.2,0,2.2,y=20,n=24))+cyl(6.,0,3.7,n=48)-bore(4)
# ---- wheel drive shaft
@drilled
def wormwheel(): return wheel_()+cyl(5.,6.99,11.3,n=48)-bore(12)
@drilled
def g_drive(): return spur(34,1.,5.,B)+cyl(5.,4.99,6.7,n=48)-bore(7)-add([cyl(3.4,-1,9,x=10.2*np.cos(a),y=10.2*np.sin(a),n=40) for a in np.arange(6)*np.pi/3])
def wedge(L=44.,w=6.,t=5.2,s=.03,c=22.): return M.extrude(CS([[(0,0),(L,0),(L,t+s*(L-c)),(0,t-s*c)]]),w)
def gwedge(): return wedge(34.,4.,4.8,.02,11.5)      # lies on its side; long edge flat, other edge sloped
ZR=-35.2                                 # roof of the wedge windows
def teard(y0,y1,x,z,r=2.7):              # round hole along y, pointed towards the print's top (-z)
    m=M.cylinder(y1-y0,r,r,48)+M.extrude(CS([[(-r*.7071,r*.7071),(0,r*1.4142),(r*.7071,r*.7071),(0,0)][::-1]]),y1-y0); return m.rotate([90,0,0]).mirror((0,0,1)).translate([x,y1,z])
def saddle(x,gap,ya=-14.8,yb=14.8):
    w=gap+2.; U=lambda r,x0,x1:AX(M.cylinder(x1-x0,r,r,128)).translate([x0,0,ZA])+box(x0,x1,-r,r,-99,ZA); 
    m=box(x-w/2,x+w/2,ya,yb,-40,TOP)-U(SADDLE,x-gap/2,x+gap/2)-U(10.9,x-w,x+w); return m-box(x-3.15,x+3.15,-40,40,ZR,-29)-box(x-w,x+w,-7.,7.,-3.2,TOP-2.4)
def frame():
    P=[saddle(XA,8.),saddle(XB,7.2)]
    P+=[box(XA,XB,s*12.2-2.6,s*12.2+2.6,TOP-5,TOP) for s in(-1,1)]                                                         # rails
    seat=cyl(14.1,1.,TOP,n=128)+cyl(13.35,-1.9,1.01,n=128); cut=cyl(SEAT,-9,TOP-.95,n=128)+cyl(10.6,-9,9,n=96)                                      # bearing goes in from below, lip above it
    fing=cyl(13.35,-3.9,-1.89,n=128)-cyl(SEAT,-9,9,n=128)+(cyl(13.,-3.9,-2.02,n=128)-cyl(11.91,-2.3,-2.01,SEAT,n=128)-cyl(11.91,-2.75,-2.29,n=128)-cyl(12.6,-3.91,-2.74,11.91,n=128))
    slots=add([box(-.9,.9,0,20,-9,2.5).rotate([0,0,a]) for a in(30,90,150,210,270,330)]); P.append(((seat-cut)+fing)-slots); hole=cyl(SEAT,-9,TOP-.95,n=128)-cyl(13,-3.95,-1.99,n=64)
    r1=box(XW-7,XA-4.2,-6.9,-3.9,-8.6,TOP)-box(XW+9,XA-7,-9,0,-20,-1)-teard(-9,0,XW,-3.); r2=box(XW-7,XA+3,15.,18.,-8.6,TOP)-box(XW+9,XA-7,9,20,-20,-1)-teard(9,20,XW,-3.)      # ears for the wheel drive shaft
    P+=[r1,r2,box(XA-5,XA+5,14.,18.,TOP-9,TOP)]
    cx0,cx1=F-.15,F+18.15                                                                                                 # gearbox bay
    P+=[box(cx0-2.1,cx1+2.6,6.5,11.5,-40,TOP)-box(cx0,cx1,0,20,-99,-6.95)-box(0,99,6.85,11.15,ZR+1,-28)-box(cx0+3,cx1-3,0,20,-9,TOP-2.4),
        box(XB,cx0,8.,13.,TOP-5,TOP),box(XB,cx0+3,-14.8,-9.8,TOP-5,TOP),box(cx0-2.1,cx0+3,-24.4,34.9,TOP-5,TOP),box(cx0+3,cx1,22.,26.,TOP-2.4,TOP),box(cx1-4,cx1,22.,26.,-6.95,TOP),box(cx0,cx0+3.,22.,26.,-6.95,TOP),
        box(cx1-4,cx1,6.5,34.9,TOP-2.4,TOP),box(cx0,cx1,32.8,34.9,-20.,TOP)-box(cx0+3,cx1-3,30,40,-17,TOP-2.4),box(cx0,cx0+5,-24.4,-21.95,-22.5,TOP)]
    return add(P)-hole
def placed():                            # everything in its working position; angle functions turn the moving parts
    q=lambda m,x:AX(m).translate([x,0,ZA]); flip=lambda m,L:m.rotate([180,0,0]).translate([0,0,L]); S=XW-10
    main=dict(main_shaft=q(bar(*MS).rotate([180,0,0]),GX1+2.),g_motor=AX(flip(g_motor(),5.)).translate([GX0,0,ZA]),crown_pinion=q(pinion_shaft_part(),XP-3.5),worm=q(worm_part(),S),crank=q(flip(crank(),4.).rotate([0,0,180]),CK),
        c1=q(clip(),XP-3.5-1.85),c2=q(clip(),XA+3.6),c3=q(clip(),S-1.85),c6=q(clip(),CK+4.05),c7=q(clip(),CK-1.85))
    st=dict(stub=bar(*SS).translate([0,0,-14.05]),crown=crownwheel().rotate([180,0,0]).translate([0,0,-8.9]),sleeve=sleeve().translate([0,0,-8.9]),pointer=pointer().rotate([180,0,0]).translate([0,0,8.8]),c4=clip().translate([0,0,8.9]))
    yy=lambda m,y:m.rotate([-90,0,0]).translate([XW,y,-3.]); wd=dict(wheel_shaft=yy(bar(*WS),-9.05),worm_wheel=yy(wormwheel(),-3.5),g_drive=yy(g_drive(),8.),c5=yy(clip(),18.2))
    mp=dict(motor_pinion=AX(flip(motor_pinion(),6.2)).translate([GX0,YM,ZA]))
    return main,st,wd,mp
S0=XW-10; CK=XW-22.6; HD=GX1+2.; MS=(HD-(CK-3.8),[HD-x-1.83 for x in(XP-3.5-1.85,XA+3.6,S0-1.85,CK+4.05,CK-1.85)])      # length, notch starts measured from the head
SS=(14.05+12.4,[14.05+8.83]); WS=(9.05+22.,[9.05+18.1])
def put(m,x,y): b=m.bounding_box(); return m.translate([x-b[0],y-b[1],-b[2]])
def plate():
    lie=lambda m:m.rotate([90,0,0]); P=[put(lie(bar(*MS)).rotate([0,0,90]),0,0),put(lie(bar(*WS)).rotate([0,0,90]),0,12),put(lie(bar(*SS)).rotate([0,0,90]),36,12),
     put(g_motor(),0,24),put(g_drive(),38,24),put(crownwheel(),76,24),put(wormwheel(),0,62),put(motor_pinion(),22,62),put(pinion_shaft_part(),40,62),put(worm_part(),56,62),put(sleeve(),62,103),put(pointer(),103,66),put(crank(),87,66)]
    P+=[put(clip(),118.,14.+i*9.6) for i in range(10)]+[put(wedge(),0,97+i*8.) for i in range(2)]+[put(gwedge(),0,113)]; return P
if __name__=='__main__':
    f=frame(); t=tm(f.rotate([180,0,0]).translate([0,0,TOP])); P=plate(); A=add(P); u=tm(A)
    for n,m,k in(('frame',f,t),('parts',A,u)): k.export('../testpiece/drive_%s.stl'%n); print(n,k.extents.round(1),'cm3 %.1f'%(m.volume()/1000),'pieces',len(m.decompose()),'watertight',k.is_watertight)
    print('parts expected',len(P))
