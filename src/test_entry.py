"""Ball entry onto the lift wheels and the screw, with a full queue pushing from behind."""
import mujoco, numpy as np, sys
from multiprocessing import Pool
HEAD='''<mujoco><compiler angle="radian"/><option timestep=".0005" gravity="{gx} {gy} -9810" integrator="implicitfast" cone="elliptic" impratio="3"/>
<default><geom solref=".0015 1" solimp=".95 .99 .02"/><default class="m"><geom contype="2" conaffinity="0" density=".00124"/></default><default class="ball"><geom contype="1" conaffinity="3" condim="6" priority="1" density=".0078" friction="{mu} .005 .06" solref=".002 .6"/></default></default><worldbody>'''
def cap(a,b,r): return '<geom class="m" type="capsule" size="%g" fromto="%s"/>'%(r,' '.join('%.3f'%v for v in (*a,*b)))
def poly(p,r): return ''.join(cap(a,b,r) for a,b in zip(p[:-1],p[1:]))
def head(p): return HEAD.format(gx=9810*np.sin(np.radians(p.get('tx',0))),gy=9810*np.sin(np.radians(p.get('ty',0))),mu=p.get('mu',.25))
def hub(p,R):
    if not p.get('grv'): return f'<geom class="m" type="cylinder" size="{R-4.6}" fromto="0 -1.6 0 0 1.6 0"/>'
    return f'<geom class="m" type="cylinder" size="{R-5}" fromto="0 -1.6 0 0 1.6 0"/>'+''.join(f'<geom class="m" type="cylinder" size="{R-.6-np.sqrt(16-2.2**2)}" fromto="0 {s*2.2} 0 0 {s*3} 0"/>' for s in (-1,1))
def wheel(p):
    R,N=30.,p.get('N',18); UC=[44.,104.,164.]; ph=np.radians(p['phi']); dc=p['dc']; pr=p['pr']; g=''
    ex,ez=-R*np.sin(ph),44-R*np.cos(ph)                    # entry point on the pitch circle, left side
    for s in (-1,1):
        L=170; sl=p.get('sl',.06)
        g+=cap((ex-L,s*3,ez-4+L*sl),(ex-p['stop'],s*3,ez-4+p['stop']*sl),1)+cap((ex-L,s*5.4,ez+1+L*sl),(ex+2,s*5.4,ez+1),.8)+cap((ex-L,s*4.7,ez+4.3+L*sl),(ex-p.get('roof',9),s*4.7,ez+4.3+p.get('roof',9)*sl),.8)
        g+=cap((ex-3,s*5.4,ez+1),(ex-8,s*5.4,ez+14),.8)
        if p.get('chk'): g+=''.join(cap((ex+dx,s*5.2,ez-3),(ex+dx+.3,s*5.2,ez+17),.8) for dx in (2.5,-1,-4.5))
        for i,c in enumerate(UC):
            if i==0:
                z0=ez+p['gz']; a0=-np.pi-np.arcsin((z0-c)/34.4); a=np.linspace(a0,np.radians(-266),40)
            else: a=np.radians(np.linspace(-94,86,40) if i==1 else np.linspace(-86,-262,40))
            q=np.c_[33.3*np.cos(a),0*a+s*4.2,c+33.3*np.sin(a)]
            if i==0 and p.get('fl'): q=np.r_[[q[0]+[-p['fl'],0,-p['fl']*p.get('fs',1.)]],q]
            g+=poly(q,1)
        g+=cap((2,s*4.3,194-2.6),(20,s*4.3,194-3.6),1)+cap((20,s*4.3,194-3.6),(26,s*3,194-5.3),1)+cap((26,s*3,194-5.3),(60,s*3,194-8),1)+cap((4,s*5.4,195),(60,s*5.4,191),.8)
    b=''
    for i,c in enumerate(UC):
        o=''; dc=p['dc'] if i==0 else .95; rk=p.get('rake',0) if i==0 else 0; off=np.radians(p.get('off',0))*(0,1,-1)[i]
        for k in range(N):
            a=2*np.pi*(k+.5)/N+off
            if 'rake' in p:                              # flat shelf, tip leading by rake
                h=4.6-dc; dl=np.tan(np.radians(rk))*h/R*(-1 if i%2==0 else 1); r0,r1=R-4.6,R-dc; A=np.array([r0*np.cos(a),r0*np.sin(a)]); B=np.array([r1*np.cos(a+dl),r1*np.sin(a+dl)]); 
                for f in np.linspace(0,1,5): q=A+(B-A)*f; o+=f'<geom class="m" type="cylinder" size="{pr}" fromto="{q[0]} -1.6 {q[1]} {q[0]} 1.6 {q[1]}"/>'
            else:
              for d,r in ((dc,pr),(dc+1.1,pr+.25),(3.4,1.6)): o+=f'<geom class="m" type="cylinder" size="{r}" fromto="{(R-d)*np.cos(a)} -1.6 {(R-d)*np.sin(a)} {(R-d)*np.cos(a)} 1.6 {(R-d)*np.sin(a)}"/>'
        b+=f'<body name="U{i}" pos="0 0 {c}"><joint name="U{i}" type="hinge" axis="0 1 0" armature="2e5" damping="20"/>{hub(p,R)}{o}</body>'
    n=p.get('n',12); B=''.join(f'<body name="b{i}" pos="{ex-12-8.1*i} 0 {ez+.1+(12+8.1*i)*p.get("sl",.06)}"><freejoint/><geom class="ball" type="sphere" size="4"/></body>' for i in range(n))
    eq='<equality><joint joint1="U1" joint2="U0" polycoef="0 -1 0 0 0" solref=".002 1"/><joint joint1="U2" joint2="U0" polycoef="0 1 0 0 0" solref=".002 1"/></equality>'
    return head(p)+g+b+B+f'</worldbody>{eq}<actuator><velocity name="U0" joint="U0" kv="1e8" forcerange="-1.5e8 1.5e8"/></actuator></mujoco>',n,3.78*2*np.pi/60,'U0',lambda x:x[2]>185 and x[0]>12
def screw(p):
    zf,ze,P=32.,152.,20.; g=''; rf=p['rf']; n=p.get('n',9); sl=p.get('sl',.07); yo=-16.
    for s in (-1,1):
        L=100; g+=cap((s*3,-13-L,zf-4+L*sl),(s*3,-13-p['stop'],zf-4+p['stop']*sl),1)+cap((s*5.2,-13-L,zf+1+L*sl),(s*5.2,-14.4,zf+1),.8)+cap((s*5.2,-14.6,zf-2),(s*5.2,-14.6,zf+4),.8)
        z0=zf+p['gz']; a=np.linspace(0,np.pi/2,9)[1:]; X,Y=p.get('gx',4.),p.get('gy',-16.); fw=p.get('fw',4.0)
        g+=poly(np.r_[[[s*fw,Y,z0],[s*fw,Y,z0+.5],[s*X,Y,z0+p.get('fh',10)],[s*X,Y,ze-7]],np.c_[s*(X-(X-3)*a/(np.pi/2)),Y-(Y+19)*(1-np.cos(a)),ze-7+3*np.sin(a)],[[s*3,yo-60,ze-8]]],1)+cap((s*5.4,yo-2,ze+1),(s*5.4,yo-60,ze-3),.8)+(''.join(cap((s*5.2,-14.2,ze+h),(s*5.2,-26,ze+h-.5),.8) for h in (-5,-1,3)) if p.get('ck') else '')
    zb=zf-5.5; zt=ze-1.5; m=int((zt-zb)/P*36); th=np.linspace(0,2*np.pi*(zt-zb)/P,m+1); h=np.c_[rf*np.cos(th),rf*np.sin(th),zb+th/(2*np.pi)*P]
    b=f'<body name="S"><joint name="S" type="hinge" axis="0 0 1" armature="2e5" damping="20"/><geom class="m" type="cylinder" size="{p.get("core",8.6)} {(zt-zb)/2+3}" pos="0 0 {(zb+zt)/2}"/><geom class="m" type="cylinder" size="{p["rd"]} 1.5" pos="0 0 {zf-6}"/>{poly(h,1)}</body>'
    B=''.join(f'<body name="b{i}" pos="0 {-24-8.1*i} {zf+.1+(11+8.1*i)*sl}"><freejoint/><geom class="ball" type="sphere" size="4"/></body>' for i in range(n))
    return head(p)+g+b+B+'</worldbody><actuator><velocity name="S" joint="S" kv="1e8" forcerange="-6e7 6e7"/></actuator></mujoco>',n,-20*2*np.pi/60,'S',lambda x:x[2]>140 and x[1]<-24
def go(a):
    k,p,T=a; s,n,w,j,done=(wheel if k=='wheel' else screw)(p); m=mujoco.MjModel.from_xml_string(s); d=mujoco.MjData(m); d.ctrl[0]=w; out={}; tq=[]; st=0
    if k=='wheel': d.joint('U0').qpos[0]=p.get('q0',0)
    # wheel phase: a pocket of U0 at the top when q=pi/2 - k*20deg ; U1 pocket at bottom at the same time
    for t in range(int(T/.0005)):
        mujoco.mj_step(m,d)
        if t%20==0:
            tq.append(abs(d.actuator_force[0])); st+=abs(d.joint(j).qvel[0])<.3*abs(w)
            for i in range(n):
                if i not in out and done(d.body(f'b{i}').xpos): out[i]=round(d.time,1)
    X=np.array([d.body(f'b{i}').xpos for i in range(n)]); off=int(sum((X[i][2]<0 or abs(X[i][1])>200 or (k=='wheel' and abs(X[i][1])>9)) and i not in out for i in range(n))); on=int(sum(i not in out and X[i][2]>(48 if k=='wheel' else 40) for i in range(n)))
    return a,len(out),on,off,n,sorted(out.values()),np.mean(tq[100:])/1e6,np.max(tq[100:])/1e6,st*.01
def show(J):
    with Pool(2) as pool:
        for a,u,on,off,n,t,q,k,st in pool.imap(go,J): print(a[0],a[1],'| up %d climbing %d lost %d of %d | stalled %.1fs torque %.2f pk %.1f |'%(u,on,off,n,st,q,k),t[-6:],flush=True)
if __name__=='__main__':
    W=dict(dc=.95,pr=.6,stop=4,phi=90,roof=14); S=dict(rf=12.6,rd=13,stop=2.6,ck=1)
    J=dict(s=[('screw',S|dict(gz=2,fw=5.4,fh=12),32),('screw',S|dict(gz=3.4,fw=5,fh=10),32),('screw',S|dict(gz=2,fw=5.4,fh=12,rf=12.),32),('screw',S|dict(gz=5,fw=5.4,fh=10),32)],
           w=[('wheel',W|dict(gz=12,fl=5),24),('wheel',W|dict(gz=14,fl=5,fs=1.4),24),('wheel',W|dict(gz=10,fl=4,fs=.7),24),('wheel',W|dict(gz=12,fl=5,dc=2.),24)])
    show(J[sys.argv[1]])
