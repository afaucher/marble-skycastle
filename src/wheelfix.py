# Undersides of the wheel house that carry themselves. Every one is shaped by hand for its place, 24 degrees or steeper.
def pxz(P,y0,y1):
    a=sum(P[k][0]*P[(k+1)%len(P)][1]-P[(k+1)%len(P)][0]*P[k][1] for k in range(len(P))); return xz(CS([P if a>0 else P[::-1]]),y0,y1)
def cone(z,r0,r1,y0,y1): return M.cylinder(y1-y0,r0,r1,128).rotate([-90,0,0]).translate([UX,y0,z])
clr_=lambda m:m-add([e for e in EV.values()])-al4-add([ycyl(UX,z,2.7,-30,30) for z in UC])
wf_add,wf_cut=[],[]
for cz,sd in((104,-1),(164,1)):      # where two drums meet, the wall ended in a hanging point: a bracket from the pier now carries it, front and back
    X=lambda u:UX+sd*u; zc=cz-32.6
    wf_add+=[pxz([(X(5),zc-7.8),(X(21.9),zc-.2),(X(21.9),zc+2),(X(5),zc+9)],16.2,20.8),pxz([(X(2),zc-9.4),(X(21.9),zc-.2),(X(21.9),zc+2.6),(X(2),zc+10.5)],-9.4,-7.2)]
    arch_=M.extrude(CS([[(-7.2,zc-12),(16.2,zc-12),(16.2,zc),(4.5,zc+8.8),(-7.2,zc)]]),24).transform([[0,0,1,min(X(12),X(36))],[1,0,0,0],[0,1,0,0]])      # the rim between the two walls starts as a pointed arch
    wf_cut.append(arch_-ycyl(UX,cz,37.15,-30,40,128))
for cz,sd in zip(UC,(1,-1,1)):      # lowest stretch of each ball guide: the underside rises away from the wall that holds it
    sec_=box(*sorted((UX-sd*6,UX+sd*16)),-30,40,cz-45,cz-20)
    wf_cut+=[(box(-120,-20,-7.2,-.01,cz-45,cz)^sec_)-cone(cz,37.6,37.6-.4*7.2,-7.2,0.),(box(-120,-20,11.5,16.2,cz-45,cz)^sec_)-cone(cz,37.6-.5*4.7,37.6,11.5,16.2)]
wf_cut+=[xz(rarch(4,z+8,z-2.5),14.,30).translate([UX,0,0]) for z in(74,134)]      # pier windows stay open over their full width
wf_cut.append(box(-60.,-54.9,7.05,11.5,122,140)); wf_cut.append(box(-89.1,-84.,7.05,11.5,62,80))      # crumbs of the guides left between gear and wall
