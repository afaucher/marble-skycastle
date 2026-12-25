"""Release a ball at the top of each real track, in every tilt direction."""
import mujoco, numpy as np
from arch import *
from multiprocessing import Pool
T = dict(np.load('../out/tracks2.npz'))
def go(a):
    k, tx, ty, mu, crr = a; c = T[k]; g = ''
    def poly(p, r): return ''.join('<geom class="m" type="capsule" size="%g" fromto="%s"/>' % (r, ' '.join('%.3f' % v for v in (*x, *y))) for x, y in zip(p[:-1], p[1:]))
    l, r = rails(c); g += poly(l, 1)+poly(r, 1); t = np.gradient(c[:, :2], axis=0); t /= np.linalg.norm(t, axis=1)[:, None]; n = np.c_[-t[:, 1], t[:, 0]]
    for s in (-1, 1):
        for h in (1.0,): g += poly(np.c_[c[:, :2]+s*n*5.4, c[:, 2]+h], .8)
    x = f'''<mujoco><option timestep=".0005" gravity="{9810*np.sin(np.radians(tx))} {9810*np.sin(np.radians(ty))} -9810" integrator="implicitfast" cone="elliptic" impratio="3"/><default><geom solref=".0015 1" solimp=".95 .99 .02"/><default class="m"><geom contype="2" conaffinity="0"/></default></default>
<worldbody>{g}<body name="b" pos="{c[3,0]} {c[3,1]} {c[3,2]+.05}"><freejoint/><geom type="sphere" size="4" contype="1" conaffinity="3" condim="6" priority="1" density=".0078" friction="{mu} .005 {crr*4}" solref=".002 .6"/></body></worldbody></mujoco>'''
    m = mujoco.MjModel.from_xml_string(x); d = mujoco.MjData(m); v = 0
    for i in range(int(25/.0005)):
        mujoco.mj_step(m, d); 
        if i % 10 == 0:
            p = d.body('b').xpos; v = max(v, np.linalg.norm(d.qvel[:3])); 
            if np.linalg.norm(p-c[-2]) < 6: return a, 'ok', round(d.time, 1), round(v), None
            if np.linalg.norm(c-p, axis=1).min() > 9: return a, 'OFF', round(d.time, 1), round(v), p.round(0).tolist()
    return a, 'STOPPED', 25, round(v), d.body('b').xpos.round(0).tolist()
if __name__ == '__main__':
    J = [(k, tx, ty, .25, crr) for crr in (.01, .025) for k in T for tx, ty in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))]
    with Pool(3) as p: Rr = p.map(go, J, chunksize=1)
    for crr in (.01, .025):
        for k in T:
            q = [r for r in Rr if r[0][0] == k and r[0][4] == crr]; print(k, 'roll-res', crr, [f'{r[1]} {r[2]}s v{r[3]}' + (f' {r[4]}' if r[4] else '') for r in q])
