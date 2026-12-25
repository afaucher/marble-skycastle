"""Real gear teeth. Every flank is cut by rolling a straight rack past the blank, so mating gears are conjugate by construction.
b = how much thinner each tooth is than the ideal (backlash per gear), sh = profile shift in modules."""
from style import *
PA=np.radians(20)
def rack(m,b=0.,add_=1.25,n=5):      # cutter: rack teeth pointing down (-y), pitch line y=0; cuts root add_*m deep
    p=np.pi*m; o=[]
    for i in range(-n,n+1):
        hw=p/4+b/2; t=np.tan(PA); d=add_*m; u=1.6*m; o.append(CS([[(i*p-hw+d*t,-d),(i*p+hw-d*t,-d),(i*p+hw+u*t,u),(i*p-hw-u*t,u)]]))
    return CS.batch_boolean(o,OP2)
from manifold3d import OpType; OP2=OpType.Add
def profile(N,m,b=.1,sh=0.,tip=1.,steps=None):      # transverse outline of a spur gear, tooth gap centred on +y
    r=N*m/2; ra=r+(tip+sh)*m; c=CS.circle(ra,N*16); R=rack(m,b); k=steps or 36; cut=[]
    for a in np.linspace(-1.25,1.25,2*k+1)*np.pi/3.2*max(1,18/N):      # one gap, whole roll
        cut.append(R.translate([r*a,r+sh*m]).rotate(float(np.degrees(a))))
    # rolling: rack moves +x by r*a while the blank turns by -a (seen from the blank: rotate by +a)
    g=CS.batch_boolean(cut,OP2)
    w=np.pi/N; Rr=ra+m; wedge=CS([[(0,0),(Rr*np.sin(w)*1.0001*-1,Rr*np.cos(w)),(-Rr*np.sin(w/2)*1.02,Rr*np.cos(w/2)*1.02),(0,Rr*1.03),(Rr*np.sin(w/2)*1.02,Rr*np.cos(w/2)*1.02),(Rr*np.sin(w)*1.0001,Rr*np.cos(w))][::-1]]); g=g^wedge
    return c-CS.batch_boolean([g.rotate(i*360./N) for i in range(N)],OP2)
def spur(N,m,w,b=.1,sh=0.,helix=0.,tip=1.):      # along +z from 0 to w; helix in degrees at the pitch circle (module m is the normal one)
    if not helix: return M.extrude(profile(N,m,b,sh,tip),w)
    h=np.radians(helix); mt=m/np.cos(h); global PA; old=PA; PA=np.arctan(np.tan(old)/np.cos(h)); f=profile(N,mt,b/np.cos(h),sh*np.cos(h),tip*np.cos(h)); PA=old
    tw=np.degrees(w*np.tan(h)/(N*mt/2)); return M.extrude(f,w,max(4,int(abs(tw)/1.)),float(tw))
def worm(r,m,L,b=.1,n=96):      # single start, right hand, axis +z from 0 to L; straight flanks in the axial plane
    p=np.pi*m; t=np.tan(PA); P=[]
    for a in np.linspace(0,2*np.pi,n,endpoint=False):
        u=abs(((a/(2*np.pi)+.5)%1-.5)*p); q=r+(p/4-b/2-u)/t; P.append((float(np.clip(q,r-1.25*m,r+m)*np.cos(a)),float(np.clip(q,r-1.25*m,r+m)*np.sin(a))))
    return M.extrude(CS([P]),L,int(L/p*n/2),float(L/p*360))
def crown(N,Np,m,ri,ro,h,b=.1,steps=20):      # face gear around +z, teeth pointing down from z=0; the pinion's axis lies at z=-Np*m/2 along +x
    base=M.cylinder(h,ro,ro,144)-M.cylinder(h*3,ri,ri,144).translate([0,0,-h]); teeth=M.cylinder(2.2*m,ro,ro,144).translate([0,0,-m])-M.cylinder(9,ri,ri,144).translate([0,0,-4]); teeth=M.cylinder(m+.01,ro,ro,144).translate([0,0,-m])-M.cylinder(9,ri,ri,144).translate([0,0,-4])
    pin=M.extrude(profile(Np,m,-b,0,1.25),ro-ri+4).transform([[0,0,1,ri-2],[1,0,0,0],[0,1,0,0]]); cut=[]      # cutter = the pinion itself, a little fatter and taller; gap on +z at angle 0
    for a in np.linspace(-1.6,1.6,2*steps+1)*360/Np: cut.append(pin.rotate([float(a+180/Np),0,0]).translate([0,0,-Np*m/2]).rotate([0,0,float(-a*Np/N)*-1]))
    return base,teeth,cut
if __name__=='__main__':
    import time; t=time.time()
    for N,m in((12,.8),(42,.8),(20,1),(60,1),(12,1),(34,1),(18,1)): q=profile(N,m); print(N,m,'area %.1f'%q.area(),'pieces',len(q.decompose()),'r',round(max(np.hypot(*np.concatenate(q.to_polygons()).T)),2),round(min(np.hypot(*np.concatenate(q.to_polygons()).T)),2),'%.1fs'%(time.time()-t))
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; f,a=plt.subplots(1,2,figsize=(20,10))
    for x,(N1,N2,m) in zip(a,((12,42,.8),(12,36,1.))):
        for q in(profile(N1,m).translate([0,0]),profile(N2,m).rotate(180.+180./N2*(1 if N1%1==0 else 0)).translate([0,(N1+N2)*m/2])):
            for p in q.to_polygons(): p=np.vstack([p,p[:1]]); x.plot(p[:,0],p[:,1])
        x.set_aspect('equal'); x.set_xlim(-8,8); x.set_ylim(-4,12); x.grid()
    f.savefig('../out/gear.png',dpi=50)
