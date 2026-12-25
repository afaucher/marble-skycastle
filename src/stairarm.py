"""Tipping arm as a castle stair flight: V trough (same ball contact as the old rods), stepped parapets, arched sides, cups for two 8 mm steel balls."""
from style import *
def rarch(a,zs,zb,x=0,n=14): t=np.linspace(0,np.pi,n); return CS([[(x+a,zb)]+[(x+a*np.cos(q),zs+a*np.sin(q)) for q in t]+[(x-a,zb)]])
def yz(poly,x0,x1): return M.extrude(CS([poly]),x1-x0).transform([[0,0,1,x0],[1,0,0,0],[0,1,0,0]])      # (y,z) section along x
def vee(x0,x1,w=4.7,t=1.2,th=1.3): # trough section: 36.9 deg faces touch the ball exactly where the rods did
    f=lambda y:-3.2+(y-2.4)*.75
    return yz([(-w-t,f(w)-th-.9),(-1.2,f(1.2)-th-.55),(1.2,f(1.2)-th-.55),(w+t,f(w)-th-.9),(w+t,f(w)),(w,f(w)),(.55,-4.59),(-.55,-4.59),(-w,f(w)),(-w-t,f(w))],x0,x1)
EDGE=[-9.2,-5,0,5,10,15,20,27]; TOP=[6.,5.2,4.4,3.6,2.8,2.2,1.6]
def arm(back,cx=6.5,L=27):
    x0=-9.2 if back else -11.4; m=[vee(x0,L)]
    for q in(-1,1):
        y0,y1=(4.7,5.9) if q>0 else(-5.9,-4.7)
        w=add([box(a,b+.01,y0,y1,-3.4-.55*i,t) for i,(a,b,t) in enumerate(zip(EDGE,EDGE[1:],TOP))])        # treads on top, stepped string below
        w+=add([box(a,b+.35,y0-(.4 if q<0 else 0),y1+(.4 if q>0 else 0),t-.8,t) for a,b,t in zip(EDGE,EDGE[1:],TOP)])
        w-=add([xz(rarch(1.25,t-2.7,-.9,x=(a+b)/2),y0-1,y1+1) for a,b,t in zip(EDGE,EDGE[1:],TOP) if t>3])
        m.append(w)
    if back: m.append(box(-9.2,-8,-5.9,5.9,-5.5,6))
    # counterweight as a little gatehouse: two arched gates at the back, steel balls pushed in through them, corbelled foot
    X0,X1=-cx-4.9,-cx+4.7; g=box(X0,X1,-9.1,9.1,-13.,-5.2)+box(X0-.5,X1,-9.4,9.4,-6.4,-5.2)
    for i in range(3): g+=box(X0+.9*(i+1),X1-.9*(i+1),-9.1+1.5*(i+1),9.1-1.5*(i+1),-14.2-1.2*i,-12.9-1.2*i)
    g+=add([box(X0-.5,X0+.7,y-1.,y+1.,-5.3,-3.6) for y in(-8.4,-4.2,0,4.2,8.4)]); m.append(g)
    link=box(-2.6,2.6,4,16,-7.6,-5)+box(-2.6,2.6,10.6,15.4,-7.6,0)+M.cylinder(5.4,2.9,2.9,40).rotate([-90,0,0]).translate([0,10.3,0])
    m+=[] if back else [box(-11.4,-9.1,min(q*4.7,q*5.9),max(q*4.7,q*5.9),-3.4,4.6) for q in(-1,1)]; m=add(m+[link])-add([M.sphere(4.05,48).translate([-cx,q*4.4,-9.6])+yz([(q*4.4+u,v) for u,v in [(-3.7,-12.2),(3.7,-12.2)]+[(3.7*np.cos(t),-9.4+3.7*np.sin(t)) for t in np.linspace(0,np.pi,16)]],-cx-9,-cx) for q in(-1,1)])-M.cylinder(12,1.1,1.1,24).rotate([-90,0,0]).translate([0,7,0])
    m-=yz([(-4.7,-1.475),(-.55,-4.59),(.55,-4.59),(4.7,-1.475),(4.7,9),(-4.7,9)],-8 if back else -12,30)           # nothing intrudes on the ball
    return m
def props(m,cx=6.5,rho=.00124,mb=2.1):
    t=tm(m); t.density=rho; V=t.mass; c=t.center_mass; I=t.moment_inertia; P=[(V,c,I)]+[(mb,np.array([-cx,q*4.4,-9.6]),np.eye(3)*.4*mb*16) for q in(-1,1)]
    M_=sum(p[0] for p in P); C=sum(p[0]*p[1] for p in P)/M_; J=sum(p[2]+p[0]*((p[1]-C)@(p[1]-C)*np.eye(3)-np.outer(p[1]-C,p[1]-C)) for p in P); return M_,C,J,V
if __name__=='__main__':
    import mujoco,test_tip as tt
    for b in(0,1):
        m=arm(b); Q=props(m); print('back',b,'stone %.2f g'%Q[3],'total %.2f'%Q[0],'cg',Q[1].round(2),'moment %.1f'%(Q[0]*Q[1][0]),'Iyy about pivot %.0f'%(Q[2][1,1]+Q[0]*(Q[1][0]**2+Q[1][2]**2)),'pieces',len(m.decompose()),'cup drop',round(m.bounding_box()[2],1))
    mj=mujoco.MjModel.from_xml_string(tt.model(dict(cw=2.1,cx=6.5,rest=4,tip=32,L=27,damp=300,mu=.25,feed=1,zf=1.5)))
    for i in(0,1): b=mj.body(f'T{i}'); print('old',i,'mass',b.mass,'cg',b.ipos.round(2),'moment',b.mass*b.ipos[0])
