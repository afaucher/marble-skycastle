"""Diagonal camshaft lift: slanted-top pistons hand balls up a slope. Frame: x along the shaft, z normal to it."""
import mujoco, numpy as np, sys
from multiprocessing import Pool
def xml(p):
    inc, A, W, ph1, sl = np.radians(p['inc']), p['A'], p['W'], np.radians(p['ph']), np.radians(p['inc']+p['sl'])
    rc = A+3.5; H = 14; n = p.get('n', int(200/W)); g = 9810; tx, ty = np.radians(p.get('tx', 0)), np.radians(p.get('ty', 0)); mu = p['mu']
    w = W-.5; hs = w/2*np.tan(sl); b = cams = ''; axis = -(rc+H)       # z=0 is the mean height of the piston-top centre
    v = [(sx*w/2, y, z) for sx in (-1, 1) for y in (-4, 4) for z in (-H+2, -sx*hs)]
    mesh = '<mesh name="pt" vertex="%s"/>' % ' '.join('%.3f' % c for q in v for c in q)
    for i in range(n):
        x = i*W; ph = ph1*i; ey, ez = A*np.sin(ph), A*np.cos(ph)
        cams += f'<geom class="cam" type="cylinder" size="{rc}" fromto="{x-2} {ey} {ez} {x+2} {ey} {ez}"/>'
        b += f'<body name="P{i}" pos="{x} 0 {A+.2}"><joint name="P{i}" type="slide" axis="0 0 1" damping="1"/><geom class="foot" type="box" size="2.2 {A+3} 1" pos="0 0 {-H+1}"/><geom class="m" type="mesh" mesh="pt" mass="1"/></body>'
    X = (n-1)*W; e0 = -W/2-1.2; e1 = X+W/2+1.2; f = np.tan(inc+.052)
    zi = -A+hs+1.0; zo = A-hs-1.4-1
    r = ''
    for s in (-1, 1):
        r += f'<geom class="m" type="capsule" size="1" fromto="-60 {s*3} {zi+(60+e0)*f} {e0} {s*3} {zi}"/><geom class="m" type="capsule" size=".8" fromto="-60 {s*5.4} {zi+5+(60+e0)*f} {e0} {s*5.4} {zi+5}"/>'
        r += f'<geom class="m" type="capsule" size="1" fromto="{e1} {s*3} {zo} {e1+60} {s*3} {zo-60*f}"/><geom class="m" type="capsule" size=".8" fromto="{e1-W} {s*5.4} {zo+6} {e1+60} {s*5.4} {zo+5-60*f}"/>'
        r += ''.join(f'<geom class="m" type="capsule" size=".8" fromto="{e0-4} {s*5.2} {z} {e1} {s*5.2} {z}"/>' for z in (-3, 2, 7))
    r += f'<geom class="m" type="box" size="1 6 9" pos="-61 0 {zi+8+55*f}"/>'
    nb = p.get('nb', 6)
    B = ''.join(f'<body name="b{i}" pos="{e0-5-i*8*np.cos(inc)} 0 {zi+4.4+(5+i*8*np.cos(inc))*f}"><freejoint/><geom class="ball" type="sphere" size="4"/></body>' for i in range(nb))
    return f'''<mujoco><compiler angle="radian"/><option timestep=".0005" gravity="{-g*np.sin(inc+tx)} {g*np.sin(ty)} {-g*np.cos(inc+tx)}" integrator="implicitfast" cone="elliptic" impratio="3"/>
<asset>{mesh}</asset><default><geom solref=".0015 1" solimp=".95 .99 .02" friction="{mu} .005 .04"/><default class="m"><geom contype="2" conaffinity="0" density=".00124"/></default><default class="cam"><geom contype="4" conaffinity="0" density=".0012" friction=".25"/></default><default class="foot"><geom contype="0" conaffinity="4" mass=".2" friction=".25"/></default><default class="ball"><geom contype="1" conaffinity="3" condim="6" priority="1" density=".0078" friction="{mu} .005 .06" solref=".002 .6"/></default></default>
<worldbody>{r}{b}<body name="C" pos="0 0 {axis}"><joint name="C" type="hinge" axis="1 0 0" armature="100"/>{cams}</body>{B}</worldbody><actuator><velocity name="C" joint="C" kv="5e8" forcerange="-3e7 3e7"/></actuator></mujoco>''', e1, nb
def go(p, T=14, log=None):
    s, e1, nb = xml(p); m = mujoco.MjModel.from_xml_string(s); d = mujoco.MjData(m); d.ctrl[0] = p['rpm']*2*np.pi/60; tq = []; done = {}
    for k in range(int(T/.0005)):
        mujoco.mj_step(m, d)
        if d.time > 1: tq.append(d.actuator_force[0])
        if k % 20 == 0:
            for i in range(nb):
                x = d.body(f'b{i}').xpos
                if i not in done and x[0] > e1+10 and abs(x[1]) < 6: done[i] = round(d.time, 1)
            if log is not None: log.append((d.time, d.body('b0').xpos.copy(), [d.joint(f'P{i}').qpos[0] for i in range(6)]))
    lost = sum(abs(d.body(f'b{i}').xpos[1]) > 9 or (d.body(f'b{i}').xpos[2] < -60 and i not in done) for i in range(nb))
    return p, len(done), int(lost), sorted(done.values()), np.mean(tq)/1e6, np.max(np.abs(tq))/1e6
def show(J):
    with Pool(4) as pool:
        for p, a, l, t, q, k in pool.imap(go, J): print({k_: v for k_, v in p.items() if k_ not in ('inc',)}, 'up %d/6 lost %d' % (a, l), t, 'torque %.2f pk %.1f' % (q, k), flush=True)
if __name__ == '__main__':
    B = dict(inc=22, A=6, W=9, ph=120, sl=8, rpm=60, mu=.25)
    show([B, B | dict(ph=90), B | dict(ph=60), B | dict(sl=5), B | dict(W=8), B | dict(W=10), B | dict(ph=180), B | dict(A=5)])
