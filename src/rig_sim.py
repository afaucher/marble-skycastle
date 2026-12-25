import mujoco, numpy as np, sys
from multiprocessing import Pool
from entry_rig import *
def xml(p):
    n=p.get('n',6); g='<geom class="m" type="%s" size="%s" pos="%s"/>'
    c=lambda a,b,r:'<geom class="m" type="capsule" size="%g" fromto="%s"/>'%(r,' '.join('%.4f'%v for v in(*a,*b)))
    G=''.join(c(a,b,1) for q in guides() for a,b in zip(q[:-1],q[1:]))
    G+=''.join('<geom class="m" type="box" size="1.5 39 41" pos="%g -53 41"/>'%(s*5.9) for s in(-1,1))+'<geom class="m" type="box" size="7.4 1.5 41" pos="0 -90.5 41"/><geom class="m" type="mesh" mesh="k"/>'
    y=YE; k=' '.join('%g %g %g'%(x,a,b) for x in(-4.5,4.5) for a,b in((y-.5,feed(y)-1),(y+7,feed(y)-1),(y-.5,feed(y)+7)))
    q=np.arange(24)*np.pi/12; cone=' '.join('%g %g %g'%(r*np.cos(a),r*np.sin(a),z) for r,z in((8.6,ZE+CZ),(13,ZE+CZ+4.4),(13,ZE+10)) for a in q)
    zb=ZF-5.5; zt=ZE-1.5; m=int((zt-zb)/P*36); th=np.linspace(0,2*np.pi*(zt-zb)/P,m+1); h=np.c_[RF*np.cos(th),RF*np.sin(th),zb+th/(2*np.pi)*P]
    S='<body name="S"><joint name="S" type="hinge" axis="0 0 1" armature="2e5" damping="20"/><geom class="m" type="cylinder" size="8.6 28.75" pos="0 0 58.25"/><geom class="m" type="cylinder" size="13 1.5" pos="0 0 31"/><geom class="m" type="mesh" mesh="c"/>%s</body>'%''.join(c(a,b,1) for a,b in zip(h[:-1],h[1:]))
    B=''.join('<body name="b%d" pos="0 %g %g"><freejoint/><geom class="ball" type="sphere" size="%g"/></body>'%(i,-24-8.3*i,feed(-24-8.1*i)+4.1,p.get('r',4)) for i in range(n))
    gx,gy=[9810*np.sin(np.radians(p.get(k_,0))) for k_ in('tx','ty')]
    return f'''<mujoco><option timestep=".0005" gravity="{gx} {gy} -9810" integrator="implicitfast" cone="elliptic" impratio="3"/><asset><mesh name="k" vertex="{k}"/><mesh name="c" vertex="{cone}"/></asset>
<default><geom solref=".0015 1" solimp=".95 .99 .02"/><default class="m"><geom contype="2" conaffinity="0" density=".00124"/></default><default class="ball"><geom contype="1" conaffinity="3" condim="6" priority="1" density="{p.get('d',.0078)}" friction="{p['mu']} .005 .06" solref=".002 .6"/></default></default>
<worldbody>{G}{S}{B}</worldbody><actuator><velocity name="S" joint="S" kv="1e8" forcerange="-6e7 6e7"/></actuator></mujoco>''',n
def go(p):
    import entry_rig; entry_rig.GX,entry_rig.GY,entry_rig.GH,entry_rig.GT=p.get('g',(entry_rig.GX,entry_rig.GY,entry_rig.GH,entry_rig.GT))
    s,n=xml(p); m=mujoco.MjModel.from_xml_string(s); d=mujoco.MjData(m); w=-p.get('rpm',20)*2*np.pi/60; d.ctrl[0]=w; up=[0]*n; st=['f']*n; tq=[]; jam=0; J=0; was=False
    for t in range(int(p['T']/.0005)):
        mujoco.mj_step(m,d)
        if t%20==0:
            f=abs(d.actuator_force[0])/1e6; tq.append(f); slow=abs(d.qvel[0])<.3*abs(w) and d.time>1; jam+=slow; J+=slow and not was; was=slow
            for i in range(n):
                x=d.body(f'b{i}').xpos
                if st[i]=='f' and x[2]>ZE-6 and x[1]<-22: st[i]='t'; up[i]+=1
                elif st[i]=='t' and x[2]<ZF+8: st[i]='f'
    lost=sum(d.body(f'b{i}').xpos[2]<25 for i in range(n)); q=np.array(tq[200:]); return p,sum(up),lost,J,jam*.01,q.mean(),np.percentile(q,99),q.max(),abs(d.qpos[0])/2/np.pi
if __name__=='__main__':
    A=dict(T=45); J=[A|dict(mu=.2,tx=1),A|dict(mu=.2,ty=-1),A|dict(mu=.25),A|dict(mu=.25,ty=1),A|dict(mu=.25,ty=-1),A|dict(mu=.3),A|dict(mu=.3,tx=-1),A|dict(mu=.35)]
    with Pool(4) as pool:
        for p,u,l,j,s,a,q,k,t in pool.imap(go,J): print({k_:v for k_,v in p.items() if k_!='T'},'lifts %d in %.1f turns, lost %d, jams %d (%.1fs) torque mean %.2f p99 %.1f max %.1f'%(u,t,l,j,s,a,q,k),flush=True)
