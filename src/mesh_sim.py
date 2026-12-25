"""Turns every gear pair of the machine with its real teeth. For each driver angle: how far can the driven gear move before teeth touch?
play = that range at the pitch circle (mm); err = how unevenly the driven gear turns (mm). JAM = no free position exists."""
import sys; from gears import *; from multiprocessing import Pool; import fcl
B=.2      # each tooth is this much thinner than ideal
def spin(m,a): return m.rotate([0,0,float(a)])
def play(free,a0,span):      # widest free interval round a0
    A=a0+np.linspace(-span,span,41); ok=np.array([free(a) for a in A]); 
    if not ok.any(): return None
    i=min(np.where(ok)[0],key=lambda k:abs(k-20)); l=i
    while l>0 and ok[l-1]: l-=1
    h=i
    while h<40 and ok[h+1]: h+=1
    def edge(good,bad):
        for _ in range(7):
            q=(good+bad)/2
            if free(q): good=q
            else: bad=q
        return good
    lo=A[0] if l==0 else edge(A[l],A[l-1]); hi=A[40] if h==40 else edge(A[h],A[h+1]); return lo,hi
def flat(a):      # parallel gears, exact outlines
    n,N1,N2,m,b,g,dc=a; p,q=profile(N1,m,b).offset(g),profile(N2,m,b).offset(g); C=(N1+N2)*m/2+dc; R=[]
    for t in np.linspace(0,360/N1,13)[:-1]:
        d=p.rotate(float(t)); a0=180+180/N2-t*N1/N2 ; x=play(lambda a:(d^q.rotate(float(a)).translate([0,C])).area()<1e-4,a0,200/N2); R.append(x and (x[0]-a0,x[1]-a0))
    return report(n,R,N2*m/2,b,g,dc)
def solid(a):      # any two solids: drv(t) and dvn(angle) give posed solids
    n,name,g,dc=a; drv,dvn,ratio,N1,N2,r,b=PAIR[name](g,dc); R=[]
    for t in np.linspace(0,360/N1,9)[:-1]:
        d=drv(t); a0=t*ratio; x=play(lambda a:(d^dvn(a)).volume()<2e-4,a0,200/N2); R.append(x and (x[0]-a0,x[1]-a0))
    return report(n,R,r,b,g,dc)
def report(n,R,r,b,g,dc):
    if any(x is None for x in R): return '%-28s grown %.2f centre %+.2f  JAM at %d of %d positions'%(n,g,dc,sum(x is None for x in R),len(R)),False
    R=np.radians(np.array(R))*r; pl=R[:,1]-R[:,0]; return '%-28s grown %.2f centre %+.2f  play %.2f..%.2f  err %.3f / %.3f mm'%(n,g,dc,pl.min(),pl.max(),np.ptp(R[:,0]),np.ptp(R[:,1])),True
grow=lambda m,g:m if g==0 else m
HX=22.; SKEW=20.374; SH=-.42; WH=4.76
def p_skew(g,dc):      # idler (axis x) drives the camshaft gear: axes 22 degrees apart, 20.37 between them along y
    a=spur(20,1.,6.,B-2.13*g).translate([0,0,-3]); b=spur(20,1.,9.,B-2.13*g,SH,S_[0]*HX).translate([0,0,-4.5]); T=lambda m:m.rotate([0,90,0])
    return (lambda t:T(spin(a,t)),lambda q:T(spin(b,q+S_[1])).rotate([0,-22,0]).translate([0,-(SKEW+dc),0]),-1.,20,20,10.,B)
def p_worm(g,dc):      # worm on the main shaft (axis x), wheel axis y, 15 above
    w=worm(6.,1.,20.,B-2.13*g).translate([0,0,-10]).rotate([0,90,0]); b=spur(18,1.,7.,B-2.13*g,0,S_[0]*WH).translate([0,0,-3.5]).rotate([-90,0,0])
    return (lambda t:w.rotate([float(t),0,0]),lambda q:b.rotate([0,float(q+S_[1]),0]).translate([0,0,15+dc]),S_[2]/18,1,18,9.,B)
def p_crown(g,dc):
    p=spur(12,1.,7.,B-2.13*g).translate([0,0,-3.5]).rotate([0,90,0]); 
    return (lambda t:p.rotate([float(t+15),0,0]).translate([18,0,-6-dc]),lambda q:CRW.rotate([0,0,float(q+S_[1])]),S_[2]/3,12,36,18.,B)
def crownwheel(ri=14.6,ro=20.,h=3.1):
    base,teeth,cut=crown(36,12,1.,ri,ro,h,.2); C=add(cut); return (base+teeth)-add([C.rotate([0,0,i*10.]) for i in range(36)])
PAIR=dict(skew=p_skew,worm=p_worm,crown=p_crown); S_=(1,0.,1); CRW=None
def find(name):      # hand of the helix, phase and direction that mesh
    global S_; best=None
    for s in((1,-1) if name!='crown' else (1,)):
        for d in((1,-1) if name!='skew' else (1,)):
            for ph in np.arange(0,360/PN[name],360/PN[name]/12):
                S_=(s,float(ph),d); drv,dvn,ra,N1,*_=PAIR[name](0,0); v=[(drv(t)^dvn(t*ra)).volume() for t in np.array([0,.2,.45,.7,1.6])*360/N1]
                if best is None or max(v)<best[0]: best=(max(v),S_)
                if best[0]==0: return best
    return best
PN=dict(skew=20,worm=18,crown=36)
def cross(a):
    global S_; name,g,dc,S_=a; return solid((name,name,g,dc))
if __name__=='__main__':
    W=sys.argv[1:] or ['flat',*PN]
    J=[]
    for n,a,b,m in(('motor 12:42 (m 0.8)',12,42,.8),('base chain 20:20',20,20,1.),('drive to wheel 1, 34:60',34,60,1.),('wheel to wheel 60:60',60,60,1.)):
        for g,dc in((0,0),(.05,0),(.05,-.1),(0,.25)): J.append((n,a,b,m,B,g,dc))
    with Pool(2) as P:
        for s,ok in P.imap(flat,J if 'flat' in W else []): print(s,flush=True)
    PN={k:v for k,v in PN.items() if k in W}
    if 'crown' in PN: CRW=crownwheel(); print('crown pieces',[round(q.volume(),1) for q in CRW.decompose()][:5])
    with Pool(3) as P: Z={k:(0,s) for k,s in dict(skew=(-1,0.,1),worm=(1,35/3,1),crown=(1,0.,-1)).items()}; print(Z)
    with Pool(3) as P:
        for s,ok in P.imap(cross,[(n,g,dc,Z[n][1]) for n in PN for g,dc in((0,0),(.05,0),(.05,-.1),(0,.25))]): print(s,flush=True)
