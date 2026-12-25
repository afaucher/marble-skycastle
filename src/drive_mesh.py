"""Turns the finished parts of drive_rig against each other in their working positions, tooth by tooth."""
import sys; from drive_rig import *; import drive_rig as D; from mesh_sim import play
from multiprocessing import Pool
def solids(g):      # g = how much every surface came out too fat
    b=B-2.13*g; bw=BW-2.31*g
    if g==0: main,st,wd,mp=placed(); return main['g_motor'],main['crown_pinion'],main['worm'],mp['motor_pinion'],st['crown'],wd['worm_wheel']
    ms.CRW=None; base,teeth,cut=gears.crown(36,12,1.,14.6,20.,3.1,.2); C=add([c for c in cut]); d=.05
    cw=((base+teeth)-add([C.rotate([0,0,i*10.]) for i in range(36)])).translate([0,0,-12+0.]); q=lambda m,x:AX(m).translate([x,0,ZA])
    return q(spur(42,.8,5.,b),GX0),q(spur(12,1.,7.,b-2.13*g),XP-3.5),q(worm_(bw),XW-10),AX(spur(12,.8,5.,b)).translate([GX0,YM,ZA]),cw,wheel_(bw).rotate([-90,0,0]).translate([XW,-3.5,-3])      # crown: both faces' growth put on the pinion
rot=dict(main=lambda m,a:m.translate([0,0,18]).rotate([a,0,0]).translate([0,0,-18]),stub=lambda m,a:m.rotate([0,0,a]),wheel=lambda m,a:m.translate([-XW,0,3]).rotate([0,a,0]).translate([XW,0,-3]),motor=lambda m,a:m.translate([0,-YM,18]).rotate([a,0,0]).translate([0,YM,-18]))
def job(a):
    n,g,off=a; mg,cp,wo,mp,cr,ww=solids(g); drv,dvn,ax,N1,N2,r,ra={'motor 12:42':(mp,mg,('motor','main'),12,42,16.8,-12/42),'crown 12:36':(cp,cr,('main','stub'),12,36,18.,1/3),'worm 1:18':(wo,ww,('main','wheel'),1,18,9.,1/18)}[n]
    dvn=dvn; mv=lambda t,q:(rot[ax[0]](drv,float(t))^rot[ax[1]](dvn,float(q)).translate(off)).volume()
    best=None
    for s in(1,-1):
        for p in np.arange(0,360/N2,360/N2/24):
            v=max(mv(t,p+s*ra*t) for t in(0.,77./N1*3,201./N1))
            if best is None or v<best[0]: best=(v,s,p)
    s,p=best[1:]; T=np.linspace(0,360/N1,7)[:-1] if N1==1 else np.r_[np.linspace(0,360/N1,7)[:-1],[95,188,277]]; R=[]
    for t in T: a0=p+s*ra*t; x=play(lambda q:mv(t,q)<2e-4,a0,200/N2); R.append(x and (x[0]-a0,x[1]-a0))
    if any(x is None for x in R): return '%-12s fat %.2f offset %s  JAM at %d of %d'%(n,g,off,sum(x is None for x in R),len(R))
    R=np.radians(np.array(R))*r; w=R[:,1]-R[:,0]; return '%-12s fat %.2f offset %-14s play %.2f..%.2f mm, unevenness %.3f mm, direction %+d'%(n,g,off,w.min(),w.max(),np.ptp(R.mean(1)),s)
if __name__=='__main__':
    J=[(n,g,o) for n,z in(('worm 1:18',2),('crown 12:36',2),('motor 12:42',1)) for g,o in((0,(0,0,0)),(.05,(0,0,0)),(.05,(0,0,-.1) if z==2 else (0,.1,0)),(0,(0,0,.25) if z==2 else (0,-.25,0)))]
    with Pool(2) as P:
        for l in P.imap(job,J): print(l,flush=True)
