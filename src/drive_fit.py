"""Can it be put together? Parts are moved in along their real path, upside down (away from the plate = -z)."""
from drive_rig import *; from drive_mesh import rot
f=frame(); main,st,wd,mp=placed(); ring=cyl(11.995,0,7,n=96)-cyl(4.485,-1,8,n=96)
bA,bB,bC=AX(ring).translate([XA-3.5,0,ZA]),AX(ring).translate([XB-3.5,0,ZA]),ring.translate([0,0,-1.96]); v=lambda a,b:round((a^b).volume(),2)
print('bearing C pushed up, overlap with the snap fingers',[(z,v(bC.translate([0,0,-z]),f)) for z in(0,.05,1,3,7,9)])
ww=wd['worm_wheel']+wd['g_drive']; print('wheel + gear lowered between the ears',[(z,v(ww.translate([0,0,-z]),f)) for z in(0,2,5,10,20,40)])
ws=wd['wheel_shaft']; print('their shaft pushed in from the front',[(y,v(ws.translate([0,-y,0]),f+ww)) for y in(0,1,5,12,25)])
cr=st['crown']+st['stub']+st['sleeve']; print('crown wheel lowered with stub and sleeve',[(z,v(cr.translate([0,0,-z]),f+bC)) for z in(0,1,3,8,15,25)])
S=add(list(main.values())); B_=bA+bB; g2=f+ws+wd['c5']
print('main shaft with its bearings lowered, against the frame',[(z,v((S+B_).translate([0,0,-z]),f)) for z in(0,.5,2,5,12,20,30)])
def free(m,part,k,N): return any((m^rot[k](part,360/N*i/24)).volume()<2e-3 for i in range(24))
for z in(.3,1,2,4,8): print('  lowered to',z,'mm: crown wheel can roll in',free(S.translate([0,0,-z]),add([st['crown'],st['stub']]),'stub',36),'| worm wheel',free(S.translate([0,0,-z]),ww,'wheel',18))
for z in(.3,1,2,4,8,16): print('  gearbox',z,'mm out: its pinion can roll in',free(S,mp['motor_pinion'],'motor',12) if z==0 else any((S^rot['motor'](mp['motor_pinion'],30*i/24).translate([0,0,-z])).volume()<2e-3 for i in range(24)))
