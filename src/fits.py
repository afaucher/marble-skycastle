"""Test 4: how tight things come out. Every hole has dots beside it: 1 dot = tightest."""
from style import *
from drive_rig import bar,clip
def bore(r,af,g,h,z0=0,n=64): return cyl(r+g,z0,z0+h,n=n)^box(-20,20,-(af/2+g),af/2+g,z0-1,z0+h+1)      # round with two flats
def dbar2(r,af,L): return (M.cylinder(L,r,r,64)^box(-20,20,-af/2,af/2,-1,L+1))
def bow(L,n,e,d,g=0.): return M.extrude(CS([[(-e-g,-L-g),(e+g,-L-g),(n+g,0),(e+g,L+g),(-e-g,L+g),(-n-g,0)]]),d+g)
H=6.; SH=4.4; PAD=1.6; add_=[]; cut=[]      # slim: a ring round every hole, thin strips with raised dots between them
def dots(x,y,k,p=2.2,r=.75): 
    for i in range(k): add_.append(cyl(r,.5,1.6,x=x+i*p-(k-1)*p/2,y=y,n=16))
def ring_(hole,h,pad=PAD): add_.append(M.extrude(hole.project().offset(pad),h)); cut.append(hole)
for i,r in enumerate((12.08,12.16,12.24)):            # bearing seats 3.6 deep over a .8 mm lip
    x,y=14.5+i*26.6,14.5; ring_(cyl(r,.8,9,x=x,y=y,n=128),SH); cut.append(cyl(10.2,-1,3,x=x,y=y,n=96)); add_.append(box(x-4.5,x+4.5,27.,34.5,0,.8)); dots(x,31.2,i+1)
ring_(cyl(14.95,.8,9,x=95.9,y=15.8,n=128)-box(80,112,-1,15.8-14.05,0,9),SH); cut.append(cyl(13.2,-1,4,x=95.9,y=15.8,n=96))   # seat of the screw's bearing ring, with its flat
add_.append(box(3.5,114.6,31.8,35.6,0,.8)); add_.append(box(93.5,98.3,31,33,0,.8))
for i,g in enumerate((.05,.10,.15,.20)): ring_(bore(2.5,4.,g,9,-1).translate([8+i*11,39.5,0]),H); dots(8+i*11,33.7,i+1)      # shaft bores with two flats
for i,r in enumerate((2.6,2.7,2.8)): ring_(cyl(r,-1,9,x=52+i*11,y=39.5,n=48),H); dots(52+i*11,33.7,i+1)                      # round holes the shaft must spin in
for i,r in enumerate((1.0,1.05,1.1,1.15)): ring_(cyl(r,-1,9,x=84+i*8.6,y=37.6,n=32),H); dots(84+i*8.6,33.7,i+1,1.8,.6)              # dowel holes from above
add_.append(box(3.5,112.4,43,47.5,0,.8)); 
for i,g in enumerate((.05,.10,.15)): ring_(bow(7.,2.,3.6,5.,g).translate([9+i*13,55,1.-g]),H); dots(9+i*13,45.2,i+1)       # bow-tie keys
for i,g in enumerate((.05,.10,.15)): ring_(box(46+i*11-2.5-g,46+i*11+2.5+g,50.5-2.5-g,50.5+2.5+g,1.,9),H); dots(46+i*11,45.2,i+1)   # fork plugs
add_.append(box(80,111.4,47,55,0,H))                                                                                     # dowel holes lying down
for i,r in enumerate((1.0,1.05,1.1,1.15)): cut.append(M.cylinder(20,r,r,32).rotate([-90,0,0]).translate([84+i*7.8,45,3.4])); dots(84+i*7.8,44.6,i+1,1.8,.6)
P=add(add_)-add(cut)
def lay(m,x,y): b=m.bounding_box(); return m.translate([x-b[0],y-b[1],-b[2]])
ring=cyl(16.2,0,6,n=96)+(cyl(14.8,-3,.01,n=96)-box(-16,16,-16,-13.9,-9,0))-cyl(12.16,-1,9,n=96)-cyl(10.4,-9,9,n=96)
loose=[lay((bar(34,(8.,24.),0.01)^cyl(2.5,-1,40,n=64)).rotate([90,0,0]).rotate([0,0,90]),0,66),lay(clip(),0,75.0),lay(clip(),12,75.0),lay(bow(7.,2.,3.6,5.),42,66),lay(box(0,5,0,5,0,9),53,64),
 lay(cyl(6.5,0,2)+cyl(4.46,2,7,n=96)+cyl(4.42,7,12,n=96)+cyl(4.38,12,17,n=96)-bore(2.5,4.,.12,30,-1),62,64),lay(ring.rotate([180,0,0]),79,61)]
if __name__=='__main__':
    A=add([P]+loose); t=tm(A); print('plate pieces',len(P.decompose()),'%.1f'%(P.volume()/1000)); print(t.extents.round(1),t.is_watertight,'pieces',len(A.decompose()),'cm3 %.0f'%(A.volume()/1000)); t.export('../testpiece/fits.stl')
