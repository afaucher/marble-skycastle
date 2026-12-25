"""Gravity-only tipping arms: ball lands near the pivot, rolls out, arm tips, ball drops to the next arm."""
import mujoco, numpy as np, json, sys
from multiprocessing import Pool
from arch import XL, XR, ZT, DZ, NARM
def model(p, n=14):
    cw, rest, tip, Ln = p['cw'], np.radians(p['rest']), np.radians(p['tip']), p['L']
    b = ''
    for i in range(NARM):
        s = 1 if i % 2 == 0 else -1; x = XL if s > 0 else XR; z = ZT-i*DZ
        # arm built level; angle>0 tips the open end down. trough = two rails + side guards + back stop
        g = ''.join(f'<geom class="arm" type="capsule" size="1" fromto="{-s*9} {q*3} -4 {s*Ln} {q*3} -4"/><geom class="arm" type="capsule" size=".8" fromto="{-s*9} {q*5.4} 1 {s*(Ln-3)} {q*5.4} 1"/>' for q in (-1, 1))
        if i or not p.get('feed'): g += f'<geom class="arm" type="capsule" size="1" fromto="{-s*9} -5 1 {-s*9} 5 1"/><geom class="arm" type="capsule" size="1" fromto="{-s*9} -5 5 {-s*9} 5 5"/>'
        g += ''.join(f'<geom type="sphere" size="4" pos="{-s*p.get("cx",6.5)} {q*4.4} -10" mass="{cw}" contype="0" conaffinity="0"/>' for q in (-1, 1))
        b += f'<body name="T{i}" pos="{x} 0 {z}"><joint name="T{i}" type="hinge" axis="0 {s} 0" range="{rest} {tip}" limited="true" damping="{p["damp"]}" armature="5" solreflimit=".004 1"/>{g}</body>'
    balls = ''.join(f'<body name="b{i}" pos="{300+20*i} 0 0" gravcomp="1"><freejoint/><geom class="ball" type="sphere" size="4"/></body>' for i in range(n))
    # catch rails at the bottom (heading -x) and backboards
    zb = ZT-NARM*DZ
    s4 = 1 if NARM % 2 == 0 else -1
    st = ''.join(f'<geom class="m" type="capsule" size="1" fromto="108 {q*3} {zb+1} 50 {q*3} {zb-6}"/><geom class="m" type="capsule" size=".8" fromto="110 {q*5.4} {zb+7} 50 {q*5.4} {zb}"/>' for q in (-1, 1))
    if p.get('feed'):
        for q in (-1, 1): st += f'<geom class="m" type="capsule" size="1" fromto="{XL-62.5} {q*3} {ZT+p["zf"]-4+2.5} {XL-12.5} {q*3} {ZT+p["zf"]-4}"/><geom class="m" type="capsule" size=".8" fromto="{XL-62.5} {q*5.4} {ZT+p["zf"]+3.5} {XL-12.5} {q*5.4} {ZT+p["zf"]+1}"/>'
    for i in range(1, NARM+1):       # curved catchers beyond each open end
        s = 1 if i % 2 == 1 else -1; x = (XR+12.5 if s > 0 else XL-12.5); z = ZT-i*DZ
        st += f'<geom class="m" type="capsule" size="1" fromto="{x} -2.5 {z+4} {x} -2.5 {z+26}"/><geom class="m" type="capsule" size="1" fromto="{x} 2.5 {z+4} {x} 2.5 {z+26}"/>'
        st += ''.join(f'<geom class="m" type="capsule" size=".8" fromto="{x} {q*5.6} {z+3} {x-s*19} {q*5.6} {z+10}"/><geom class="m" type="capsule" size=".8" fromto="{x} {q*5.6} {z+14} {x-s*19} {q*5.6} {z+18}"/>' for q in (-1, 1))
    return f'''<mujoco><compiler angle="radian"/><option timestep=".0005" gravity="{9810*np.sin(np.radians(p.get("tx",0)))} {9810*np.sin(np.radians(p.get("ty",0)))} -9810" integrator="implicitfast" cone="elliptic" impratio="3"/>
<default><geom solref=".0015 1" solimp=".95 .99 .02"/><default class="m"><geom contype="2" conaffinity="0"/></default><default class="arm"><geom contype="2" conaffinity="0" density=".00124"/></default><default class="ball"><geom contype="1" conaffinity="3" condim="6" priority="1" density=".0078" friction="{p['mu']} .005 .06" solref=".002 .55"/></default></default>
<worldbody>{st}{b}{balls}</worldbody></mujoco>'''
def run(p, T=16, n=14, log=False):
    m = mujoco.MjModel.from_xml_string(model(p, n)); d = mujoco.MjData(m); nxt = 0; F = []; tin, tout, lost = {}, {}, 0
    zb = ZT-NARM*DZ
    for k in range(int(T/.0005)):
        if d.time >= nxt*p['dt'] and nxt < n:
            j = m.joint(m.body(f'b{nxt}').jntadr[0]); q, v = j.qposadr[0], j.dofadr[0]
            V = p.get('v', 90); d.qpos[q:q+7] = [XL-50, 0, ZT+p['zf']+2.1, 1, 0, 0, 0] if p.get('feed') else [XL-2, 0, ZT+2, 1, 0, 0, 0]; d.qvel[v:v+6] = [V, 0, 0, 0, V/4, 0]; m.body_gravcomp[m.body(f'b{nxt}').id] = 0; tin[nxt] = d.time; nxt += 1
        mujoco.mj_step(m, d)
        if k % 20 == 0:
            for i in range(nxt):
                x = d.body(f'b{i}').xpos
                if i not in tout and x[0] < XL-11 and abs(x[2]-(zb-1)) < 12: tout[i] = d.time
            if log: F.append((d.time, [d.body(f'b{i}').xpos.copy() for i in range(n)], [d.joint(f'T{i}').qpos[0] for i in range(NARM)]))
    fell = [i for i in tin if i not in tout and d.body(f'b{i}').xpos[2] < zb-15]
    tr = [round(tout[i]-tin[i], 2) for i in sorted(tout)]
    return dict(p=p, inn=len(tin), out=len(tout), fell=len(fell), stuck=len(tin)-len(tout)-len(fell), transit=tr), F, tin, tout
def go(p): return run(p)[0]
def lambda_go(p): return run(p, T=11, n=5)[0]
if __name__ == '__main__':
    B = dict(cw=2.1, cx=6.5, rest=4, tip=32, L=27, damp=300, dt=1.765, feed=1, zf=1.5)
    J = [B | dict(mu=mu, v=v, tx=tx, ty=ty) for mu in (.15, .35) for v in (80, 250) for tx, ty in ((1, 0), (-1, 0), (0, 1), (0, -1))]
    with Pool(2) as pool:
        for r in pool.imap(lambda_go, J): print({k: r['p'][k] for k in ('v', 'mu', 'tx', 'ty')}, 'in', r['inn'], 'out', r['out'], 'fell', r['fell'], r['transit'][-4:], flush=True)
