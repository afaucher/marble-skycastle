"""Test 2: road slope plate. Rows of lanes, straight - S bend - straight, castle groove (37 deg sides) and a flatter one (20 deg)."""
import sys,numpy as np; from entry_rig import M,CS,OP,tm
SL=(3,5,7,9); GV=(37,20); PITCH=16.5; BASE=1.2; ZEND=7.0     # ZEND: ball centre at the low end
def path(L1=42.,R=16.,A=50.,L2=26.,ds=.8):
    p=[np.zeros(2)]; h=0.; out=[(0,0)]
    n=lambda L:int(round(L/ds))
    S=[(0,L1),(1/R,R*np.radians(A)),(-1/R,R*np.radians(A)),(0,L2)]; x=y=0.
    for k,L in S:
        m=n(L)
        for i in range(m): h+=k*L/m; x+=np.cos(h-k*L/m/2)*L/m; y+=np.sin(h-k*L/m/2)*L/m; out.append((x,y))
    return np.array(out)
XY=path(); S_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(XY,axis=0),axis=1))]
def cz(deg): return ZEND+(S_[-1]-S_)*np.tan(np.radians(deg))
def lane(deg,g,wall=1.3,top=1.2,ext=6.):
    a=np.radians(g); z=cz(deg); c=np.c_[XY,z]; c=np.r_[[c[0]+(c[0]-c[1])/np.linalg.norm(XY[0]-XY[1])*ext],c,[c[-1]+[ext+1.,0,0]]]      # last stretch is level: the catch
    t=np.gradient(c[:,:2],axis=0); t/=np.linalg.norm(t,axis=1)[:,None]; nr=np.c_[-t[:,1],t[:,0],0*t[:,0]]; W=4.7; O=W+wall; hx=lambda x:-4/np.cos(a)+x*np.tan(a); fl=-4.6; xf=max(.55,(fl+4/np.cos(a))/np.tan(a)); wtop=max(top,hx(W)+.8)
    sec=[]
    for q in(-1,1): sec+=[[(q*W,-99),(q*O,-99),(q*O,wtop),(q*W,wtop)],[(q*xf,-99),(q*W,-99),(q*W,hx(W)),(q*xf,fl)]]
    sec+=[[(-xf,-99),(xf,-99),(xf,fl),(-xf,fl)]]; o=[]
    for i in range(len(c)-1):
        for pl in sec: o.append(M.hull_points(np.array([(*(c[j,:2]+nr[j,:2]*u),0. if v<-50 else c[j,2]+v) for j in(i,i+1) for u,v in pl])))
    m=M.batch_boolean(o,OP); e=c[-1]; s=c[0]
    return m+M.cube([1.6,2*O,e[2]+2.5]).translate([e[0]-.2,e[1]-O,0])+M.cube([1.6,2*O,s[2]+wtop]).translate([s[0]-1.4,s[1]-O,0])
def rows():
    r=[]
    for j,g in enumerate(GV):
        for i,d in enumerate(SL): r.append((d,g,(j*len(SL)+i)*PITCH+j*4.))
    return r
if __name__=='__main__':
    print('lane length %.0f'%S_[-1],'sideways',XY[-1].round(1))
    m=M.batch_boolean([lane(d,g).translate([0,y,0]) for d,g,y in rows()],OP); print([round(v,1) for v in m.bounding_box()],'cm3 %.0f'%(m.volume()/1000),'pieces',len(m.decompose()))
