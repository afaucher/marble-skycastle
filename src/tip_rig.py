"""Test 3: two tipping arms on 2 x 12 mm dowels, cut from the castle's own arms, forks and wall positions. Castle coordinates; z 122 is the table."""
import sys,json,struct; from style import *; from stairarm import arm,props,rarch; import split
ZT,DZ,XL,XR=181.,31.,64.,100.; ZB=122.
def xzp(P,y0,y1): c=CS([P]); return xz(c if c.area()>0 else CS([P[::-1]]),y0,y1)
def yzp(P,x0,x1): c=CS([P]); c=c if c.area()>0 else CS([P[::-1]]); return M.extrude(c,x1-x0).transform([[0,0,1,x0],[1,0,0,0],[0,1,0,0]])
forks=sorted(split.load((),extra=True)['forks'].decompose(),key=lambda q:-q.bounding_box()[5])[:2]
def pose(i,a): m=arm(i>0,6.5).rotate([0,float(a),0]); m=m if i==0 else m.mirror((1,0,0)); return m.translate([XL if i==0 else XR,0,ZT-i*DZ])
forks=[f+box(*sorted(((XL if i==0 else XR)+s*11,(XL if i==0 else XR)+s*16)),18.9,23.4,ZT-i*DZ-2.5,ZT-i*DZ+3.5) for i,(f,s) in enumerate(zip(forks,(1,-1)))]      # tongue runs to the top face, so the fork prints flat
# room: every position of both arms plus 0.7 mm all round, and the pockets the forks plug into
g_=[(x,y,z) for x in(-.7,.7) for y in(-.7,.7) for z in(-.7,.7)]
sw=add([pose(i,q).translate(d) for i in(0,1) for q in np.linspace(0,24,7) for d in g_])
FP=[]
for i in(0,1):
    x_,z_,s_=(XL,ZT,1) if i==0 else (XR,ZT-DZ,-1); fb=lambda u0,u1,y0,y1,w0,w1:box(*sorted((x_+s_*u0,x_+s_*u1)),y0,y1,z_+w0,z_+w1)
    FP+=[fb(10.92,16.08,18,23.6,-2.58,3.58)+M.batch_hull([fb(10.92,16.08,18,23.6,3.5,3.58),fb(13.4,13.6,18,23.6,4.7,4.71)])]
Y0,Y1=19.12,24.6
body=box(20,117,-22,Y1,ZB,ZB+3)+box(46.5,115.5,Y0,Y1,ZB,193)                                        # table plate, back wall
body-=xz(rarch(8,ZB+24,ZB+12,x=64),0,40)+xz(rarch(8,162,152,x=64),0,40)+xz(rarch(8,ZB+24-8,ZB+8,x=100),0,40)            # windows: less plastic
body+=box(112.17,115.5,-19.5,Y1,ZB,193)-yzp([(-16.3,ZB+3),(-16.3,146.),(0,153),(16.6,146),(16.6,ZB+3)],100,130)       # right wall with the gate the second arm's tail swings through
body+=xzp([(112.3,157.2),(105.8,163.6),(105.8,193),(112.3,193)],-19.5,Y1)                                   # the ball off the first arm bounces here, as in the tower
# catch tray, with a low divider that keeps balls away from the second arm's weight
body+=box(20,117,-22,-19.6,ZB,ZB+12)+box(20,22,-22,Y1,ZB,ZB+12)+box(91,93,-22,Y1,ZB,ZB+9)+box(20,48,Y1-2.4,Y1,ZB,ZB+15)
# feed: drop one ball in the cup at the top; it reaches the first arm at the speed it has in the castle
P0,P1=np.array([24.,0,190.6]),np.array([49.3,0,182.65]); t_=(P1-P0)/np.linalg.norm(P1-P0)
def path(r,d=0): 
    q=[P0+[0,0,d],P1+[0,0,d]]; return M.batch_hull([M.sphere(r,32).translate(p.tolist()) for p in q])
sl=(P1-P0)[2]/(P1-P0)[0]; zc=lambda x:P0[2]+sl*(x-P0[0])
ch=xzp([(18.,zc(18)+4),(49.4,zc(49.4)+4),(49.4,zc(49.4)-8),(46.4,zc(46.4)-14),(46.4,ZB),(18,ZB)],-7,7)
V=M.batch_hull([yzp([(-4.8,-1.4),(-.55,-4.59),(.55,-4.59),(4.8,-1.4),(4.8,12),(-4.8,12)],x,x+.01).translate([0,0,zc(x)]) for x in(20.,49.5)]); ch=ch-V
ch-=add([M.extrude(CS([[(x+a*np.cos(q),zs+a*1.15*np.sin(q)) for q in np.linspace(0,np.pi,16)]+[(x-a,ZB+14),(x+a,ZB+14)]]),40).rotate([90,0,0]).translate([0,20,0]) for x,a,zs in((33.,9.,160.),)])
body=body+ch+box(18,48,-7,Y1,ZB,ZB+3)+box(18,21,-7,7,ZB,190)
body=body-sw-add(FP); body=add([q for q in body.decompose() if q.volume()>20])
pins=[M.cylinder(12,1.,1.,24).rotate([-90,0,0]).translate([x,7,z]) for x,z in((XL,ZT),(XR,ZT-DZ))]
def flat(m): b=m.bounding_box(); return m.translate([-b[0],-b[1],-b[2]])
if __name__=='__main__':
    print('stand pieces',len(body.decompose()),np.round(body.bounding_box(),1).tolist(),'cm3',round(body.volume()/1000,1)); hit=0
    for i in(0,1):
        s=[(q,round((pose(i,q)^(body+add(forks))).volume(),2)) for q in np.arange(0,27.1,1)]; fr=[q for q,v in s if v<.03]; print('arm',i+1,'swings free from',min(fr),'to',max(fr)); 
    from itertools import product
    for i,way in((0,[(0,0,0),(0,-5.5,0),(0,-45,0)]),(1,[(0,0,0),(0,-5.5,0),(-8.5,-5.5,0),(-8.5,-5.5,3),(-8.5,-45,3)])):
        o=pose(i,4)+forks[i]; rest=body if i==0 else body; w=0
        for a,b in zip(way,way[1:]):
            for u in np.linspace(0,1,9): w=max(w,(o.translate((np.array(a)*(1-u)+np.array(b)*u).tolist())^rest).volume())
        print('arm',i+1,'with its fork comes out: overlap on the way %.3f'%w)
    print('forks in stand %.3f, arm/arm %.3f'%((add(forks)^body).volume(),max((pose(0,a)^pose(1,b)).volume() for a in(4,23) for b in(4,23))))
    fk=[flat(f.rotate([180,0,0])) for f in forks]; ar=[flat(pose(0,0).translate([0,0,0]).rotate([0,-90,0])),flat(arm(True,6.5).mirror((1,0,0)).rotate([0,90,0]))]
    x=0; pl=[]
    for q in fk+ar: b=q.bounding_box(); pl.append(q.translate([x,0,0])); x+=b[3]+8
    for n,m in(('tip_stand',flat(body)),('tip_arms',add(pl[2:])),('tip_forks',add(pl[:2]))):
        t=tm(m); nz=t.face_normals[:,2]; c=t.triangles_center[:,2]; k=(nz<-.94)&(c>.3); print(n,'size',t.extents.round(1).tolist(),'closed',t.is_watertight,'flat undersides mm2 %.0f'%t.area_faces[k].sum(),[(np.round(t.triangles_center[j]).tolist(),round(t.area_faces[j],1)) for j in np.where(k)[0][np.argsort(-t.area_faces[k])][:5]]); t.export('../testpiece/%s.stl'%n)
    out=open('../sim/tip.bin','wb')
    def put(ty,par,T): T=T[np.linalg.norm(np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]),axis=1)>1e-9]; par=(list(map(float,par))+[0]*16)[:16]; out.write(struct.pack('<ii16d',ty,len(T),*par)); out.write(T.astype('<f8').tobytes())
    s_=tm(body+add(forks)); put(0,[],s_.triangles)
    for i in(0,1):
        M_,C,J,_=props(arm(i>0,6.5),6.5); s=1 if i==0 else -1; m=arm(i>0,6.5); m=m if s>0 else m.mirror((1,0,0)); t=tm(m); piv=[XL if s>0 else XR,0,ZT-i*DZ]; I=J[1,1]+M_*(C[0]**2+C[2]**2)
        put(3,[*piv,0,s,0,M_,C[0]*s,C[1],C[2],I,300.,np.radians(4),np.radians(23 if i==0 else 22)],t.vertices[t.faces]+piv)
    out.close()
