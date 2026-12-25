import re
s=open('entry_rig_v1.py').read()
def R(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a); s=s.replace(a,b)
s,k=re.subn(r"for y in ?\(-88,14\)\]\)\+cyl\(16\.5,0,28\.3\)","for y in(-88,16)])+cyl(19,0,28.3)+((cyl(19,0,ST)-cyl(15,-1,ST+1))^box(-20,20,-3,20,0,200))",s); assert k==1
i=s.index("    b-=cyl(BOD/2,-1,BW+.2)"); j=s.index("def screw():")
s=s[:i]+"""    b-=cyl(9.6,10,30)+cyl(BOD/2,21,29)+cyl(BOD/2,27.9,28.31,BOD/2+.4)
    return b-cyl(3.2,10,30,n=32).rotate([-90,0,0]).translate([0,0,ZE+6])      # reach for the lock screw
"""+s[j:]
R("def body():","""ST=ZE+15.                     # top of the half-round back wall that carries the top bearing
CB=ZE+11.                     # underside of the cap; bearing sits CB+.5 .. CB+7.5
def cap_():
    c=cyl(21.6,CB,CB+9.2)+cyl(21.6,CB+9.2,CB+9.6,21.2)-cyl(BOD/2,CB-1,CB+7.5)-cyl(9.6,CB,CB+12)-cyl(BOD/2+.4,CB-.01,CB+.4,BOD/2)
    return c-((cyl(19+SNUG,CB-1,ST+.3)-cyl(15-SNUG,CB-2,ST+1))^box(-25,25,-3-SNUG,25,0,200))
def spacer(): return cyl(6.,CB+7.5,CB+10.6)-cyl(4.65,0,200)
def half(r=4.):               # half a ball, flat side down, with a hole for a filament pin
    return (M.sphere(r,96)^(cyl(r-.2,0,.2,r)+cyl(9,.2,9)))-cyl(1.,-1,2.4,n=32)
def body():""")
R("L0,L1=1.,ZE+22","L0,L1=14.,ZE+32"); R("z=ZE+10.3;","z=CB+10.6;"); R("-(ZE+10.3)","-(CB+10.6)")
R("washer=lambda","cap=lambda m:m.rotate([180,0,0]).translate([0,0,CB+9.6]),spacer=lambda m:m.translate([0,0,-CB-7.5]),washer=lambda")
R("washer=washer(),","washer=washer(),cap=cap_(),spacer=spacer(),"); R("for a in (.2,21)]","for a in (21,CB+.5)]")
R("N=list(P_)+['brg_low','brg_up']","h=tm(half()); h.export(O+'ball_half.stl'); print('half ball',h.is_watertight,h.extents.round(2),'solid printed ball %.2f g'%(2*h.volume*.00124)); N=list(P_)+['brg_low','brg_top']")
open('entry_rig.py','w').write(s)
s=open('rig_sim.py').read()
R('<geom class="ball" type="sphere" size="4"/></body>\'%(i,','<geom class="ball" type="sphere" size="%g"/></body>\'%(i,')
R("feed(-24-8.1*i)+4.1) for","feed(-24-8.1*i)+4.1,p.get('r',4)) for")
R("-24-8.1*i,feed","-24-8.3*i,feed"); R('density=".0078"','density="{p.get(\'d\',.0078)}"')
open('rig_sim.py','w').write(s)
