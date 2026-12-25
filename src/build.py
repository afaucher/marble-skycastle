"""Generate the MJCF model from the layout + routed tracks."""
import numpy as np, json
from layout import *
_z = np.load('../out/route.npz'); Q = {k: _z[k] for k in _z.files}; _z.close()
WCAM = 7.0                                # eccentric cam radius
WTOP = UTOP - 1.0                         # mean ball height on the wave
def build(mu=0.25, crr=0.01, nA=30, nB=16, rpm=dict(up=4.0, screw=24.0, wave=70.0, down=6.0)):
    g, bodies, vis = [], [], {}
    def cap(a, b, r=RAIL_R, extra=''):
        if np.linalg.norm(np.subtract(b, a)) < 1e-6: return
        g.append('<geom class="env" type="capsule" size="%.3f" fromto="%s" %s/>' % (r, ' '.join('%.4f' % v for v in (*a, *b)), extra))
    def poly(p, name, r=RAIL_R, visible=True):
        for a, b in zip(p[:-1], p[1:]): cap(a, b, r)
        if visible: vis.setdefault('rails', []).append(dict(track=name, r=r, p=np.round(p, 2).tolist()))
    def track(c, name, guard=True, k0=.008, skip=(0, 0)):
        l, r = rails(c); poly(l, name); poly(r, name)
        if guard:                          # third rail on the outside of every bend
            k = curvature(c); t = np.gradient(c[:, :2], axis=0); t /= np.linalg.norm(t, axis=1)[:, None]
            n = np.c_[-t[:, 1], t[:, 0]]
            for sgn in (1, -1):
                on = np.convolve((-sgn*k > k0).astype(float), np.ones(9), 'same') > 0
                on[:skip[0]] = False; on[len(on)-skip[1]:] = False
                i = 0
                while i < len(on):
                    if on[i]:
                        j = i
                        while j+1 < len(on) and on[j+1]: j += 1
                        if j-i > 3: poly(np.c_[c[i:j+1, :2]+sgn*n[i:j+1]*5.6, c[i:j+1, 2]+.8], name, .8)
                        i = j+1
                    else: i += 1
    def arc(cx, cz, R, a0, a1, name, y=GAUGE, n=28):
        a = np.radians(np.linspace(a0, a1, n))
        for s in (-1, 1): poly(np.c_[cx+R*np.cos(a), np.full(n, s*y), cz+R*np.sin(a)], name)
    # ---------- star wheels
    def star(name, cx, cz, Rp, N, w, phase, tip):
        """profile pins collide; the real outline is exported for drawing/CAD"""
        rn = 4.4; o = []
        for i in range(N):                       # one slim finger between neighbouring pockets
            a = 2*np.pi*(i+.5)/N
            for dd in (-tip, 2.4, 3.6):
                pr = min((Rp-dd)*np.sin(np.pi/N)-np.sqrt(max(16-dd*dd, 0))-.4, 2.4); x, z = (Rp-dd)*np.cos(a), (Rp-dd)*np.sin(a)
                o.append('<geom class="mech" type="cylinder" size="%.2f" fromto="%.3f -1.6 %.3f %.3f 1.6 %.3f"/>' % (pr, x, z, x, z))
        bodies.append('<body name="%s" pos="%.3f 0 %.3f"><joint name="%s" type="hinge" axis="0 1 0" damping="20" armature="200"/>'
                      '<geom type="cylinder" size="%.2f" fromto="0 -1.5 0 0 1.5 0" mass="9" contype="0" conaffinity="0"/>%s</body>' % (name, cx, cz, name, Rp-5, ''.join(o)))
        vis.setdefault('stars', []).append(dict(name=name, c=[cx, 0, cz], Rp=Rp, N=N, rn=rn, tip=tip, w=w, phase=phase))
    # hinge about +Y: positive angle turns z->x, i.e. clockwise seen from the front
    wu = rpm['up']*2*np.pi/60; wd = rpm['down']*2*np.pi/60
    act, drive = [], {}
    for i, cz in enumerate(UC):
        s = 1 if i % 2 == 0 else -1
        # tangent points must see a pocket from both wheels at once
        a = np.pi/2 if True else 0
        # local pocket angles 2*pi*i/N; world angle = local - q.  wheel0: pocket at top when q=0 needs local offset
        ph = {0: 0.0, 1: 0.0, 2: 0.0}[i]
        star('U%d' % (i+1), UX, cz, URP, UN, s*wu, ph, -1.3)
        drive['U%d' % (i+1)] = (s*wu, None)
    dt = [Q['ring1'][0, 2]+2*DRP, Q['ring1'][-1, 2], Q['ring2'][-1, 2]]
    db = [Q['ring1'][0, 2], Q['ring2'][0, 2], Q['ret'][0, 2]]
    for i in range(3):
        star('D%d' % (i+1), DX, db[i]+DRP, DRP, DN, wd, 0, -1.3); drive['D%d' % (i+1)] = (wd, None)
    c4 = 4.35
    arc(UX, UC[0], URP+c4, -90, -266, 'A'); arc(UX, UC[1], URP+c4, -94, 86, 'A'); arc(UX, UC[2], URP+c4, -86, -262, 'A')
    for i in range(3): arc(DX, db[i]+DRP, DRP+c4, 58, -92, 'A')
    # ---------- circuit A tracks
    def over(c, h=3.0, end=9.0, L=26.0):           # ride up over the fingers, stop short of top centre
        c = c.copy(); x = DX-c[:, 0]; tail = (np.arange(len(c)) > len(c)*.6)
        w = np.clip((L+end+40-x)/40, 0, 1)*tail; c[:, 2] += h*w*w*(3-2*w)
        return c[~(tail & (x < end))]
    track(over(Q['ring1']), 'A'); track(over(Q['ring2']), 'A'); track(Q['ret'], 'A')
    r_ = Q['ret'][-34:]; t_ = np.gradient(r_[:, :2], axis=0); t_ /= np.linalg.norm(t_, axis=1)[:, None]; n_ = np.c_[-t_[:, 1], t_[:, 0]]
    for s in (-1, 1): poly(np.c_[r_[:, :2]+s*n_*4.7, r_[:, 2]+3.0], 'A', .8)
    # wave: entry rail, pistons, exit rail
    x0, x1 = -39.0, 39.0; n = int(round((x1-x0)/WP))+1; px = np.linspace(x0, x1, n)
    zin = UTOP; hi = WTOP+WA
    ent = np.array([[UX+3, 0, zin-.3], [UX+20, 0, zin-.9], [x0-4.4, 0, zin-2.6]]); u = np.linspace(0, 1, 16)
    ent = np.c_[np.interp(u, [0, .5, 1], ent[:, 0]), np.zeros(16), np.interp(u, [0, .5, 1], ent[:, 2])]
    track(ent, 'A', False)
    ex = np.c_[np.linspace(x1+4.4, DX+4, 14), np.zeros(14), np.linspace(WTOP-1.6, db[0]+2*DRP+.2, 14)]
    track(over(ex), 'A', False)
    for s in (-1, 1): poly(np.array([[x, s*5.2, WTOP+1.0] for x in np.linspace(x0-10, x1+10, 12)]), 'A', .8)
    ptop0 = WTOP-BALL_R; cz = ptop0-16-WCAM-3; vis['wave'] = dict(px=px.tolist(), top=ptop0, cam=WCAM, A=WA, cz=cz, wp=WP)
    cams = ''
    for i, x in enumerate(px):
        ph = 2*np.pi*(x-x0)/WL
        # want z = A cos(wt - kx): eccentric starts at angle -kx from vertical, shaft turns about +X
        ey, ez = WA*np.sin(ph), WA*np.cos(ph)     # +X rotation by q maps (y,z): z' = z cos q + y sin q
        cams += '<geom class="cam" type="cylinder" size="%.2f" fromto="%.3f %.4f %.4f %.3f %.4f %.4f"/>' % (WCAM, x-1.8, ey, ez, x+1.8, ey, ez)
        bodies.append('<body name="P%d" pos="%.3f 0 0"><joint name="P%d" type="slide" axis="0 0 1" damping=".5"/>'
            '<geom class="foot" type="box" pos="0 0 %.3f" size="2 6 1"/>'
            '<geom class="mech" type="box" pos="0 0 %.3f" size="1.9 3.8 %.3f" mass=".7"/>'
            '<geom class="mech" type="cylinder" size="1.0" fromto="-1.75 -3.8 %.3f -1.75 3.8 %.3f"/><geom class="mech" type="cylinder" size="1.0" fromto="1.75 -3.8 %.3f 1.75 3.8 %.3f"/></body>'
            % (i, x, i, cz+WCAM+1, (cz+WCAM+ptop0)/2, (ptop0-cz-WCAM)/2, ptop0-1, ptop0-1, ptop0-1, ptop0-1))
    bodies.append('<body name="CAM" pos="0 0 %.3f"><joint name="CAM" type="hinge" axis="1 0 0" damping="20" armature="100"/>%s</body>' % (cz, cams))
    drive['CAM'] = (rpm['wave']*2*np.pi/60, None)
    # ---------- screw + guides (ball column faces the viewer, azimuth -Y)
    zf, ze = Q['braid'][-1, 2], Q['braid'][0, 2]
    zfl = zf-BALL_R-.5                      # turntable top
    zb, zt = zfl-1.0, SEXIT-1.5; L = zt-zb; m = int(L/SPITCH*36); th = np.linspace(0, 2*np.pi*L/SPITCH, m+1)
    h = ''
    for rr, dz in ((11.6, 0.),):
        hp = np.c_[rr*np.cos(th), rr*np.sin(th), zb+dz+th/(2*np.pi)*SPITCH]     # right-handed
        h += ''.join('<geom class="mech" type="capsule" size="1" fromto="%s"/>' % ' '.join('%.4f' % v for v in (*a, *b)) for a, b in zip(hp[:-1], hp[1:]))
    bodies.append('<body name="SCREW"><joint name="SCREW" type="hinge" axis="0 0 1" damping="20" armature="200"/>'
                  '<geom class="mech" type="cylinder" size="8.6 %.2f" pos="0 0 %.2f" mass="30"/><geom class="mech" type="cylinder" size="13.5 1.5" pos="0 0 %.3f"/>%s</body>' % (L/2+4, (zb+zt)/2, zfl-1.5, h))
    drive['SCREW'] = (-rpm['screw']*2*np.pi/60, None)    # left-hand rotation lifts a right-hand flight
    vis['screw'] = dict(zb=zb, zt=zt, pitch=SPITCH, r=11.6, core=8.6, floor=zfl)
    yo = -(SRB+3)
    for s in (-1, 1):       # guide rods: flare at the feed, bend outward into the exit rails
        a = np.linspace(0, 1, 7)
        low = np.c_[s*(5.5-1.5*np.clip(a*1.6-.6, 0, 1)), np.full(7, yo), zf-3+16*a]
        pts = np.r_[low, [[s*4.0, yo, z] for z in np.linspace(zf+15, ze-9, 12)]]
        a = np.linspace(0, np.pi/2, 9)[1:]
        pts = np.r_[pts, np.c_[s*(4-1.0*a/(np.pi/2)), yo-3*(1-np.cos(a)), ze-7+3*np.sin(a)]]
        poly(pts, 'B')
    b = Q['braid'].copy(); k = np.argmax(b[:, 1] < yo-3); start = b[k:]
    track(start, 'B', skip=(4, 3))
    for s in (-1, 1): poly(np.array([[s*5.4, y, zf+(yo-y)*.04+1] for y in np.linspace(yo-14, yo-1.5, 6)]), 'B', .8)
    # ceiling stop above the exit so a late ball cannot ride over the top
    vis['tracks'] = {k: np.round(Q[k], 2).tolist() for k in Q}
    # ---------- balls
    balls = []
    def put(c, d0, n, tag, gap=8.9, off=0):
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]
        for i in range(n):
            d = s[-1]-d0-i*gap; p = [np.interp(d, s, c[:, j]) for j in range(3)]
            balls.append('<body name="%s%d" pos="%.4f %.4f %.4f"><freejoint/><geom class="ball" type="sphere" size="4"/></body>' % (tag, i+off, p[0], p[1], p[2]+.05))
    n1 = 16; put(Q['ret'], 6, n1, 'a'); a2 = len(balls); put(over(Q['ring2']), 6, nA-n1, 'a', off=n1); put(Q['braid'], 9, nB, 'b')
    eq = ''.join('<joint joint1="%s" joint2="%s" polycoef="%.6f %d 0 0 0" solref="0.002 1"/>' % e for e in (('U2', 'U1', 0., -1), ('U3', 'U1', np.pi, 1), ('D2', 'D1', 0, 1), ('D3', 'D1', 0, 1)))
    for nme in ('U1', 'D1', 'CAM', 'SCREW'):
        act.append('<velocity name="%s" joint="%s" kv="%g" forcerange="-3e7 3e7"/>' % (nme, nme, 5e8))
    xml = f'''<mujoco model="marble_machine"><compiler angle="radian" autolimits="true"/>
<option timestep="0.0005" gravity="0 0 -9810" integrator="implicitfast" cone="elliptic" impratio="3" iterations="30" tolerance="1e-7"/>
<size memory="200M"/><default><geom solref="0.0015 1" solimp="0.95 0.99 0.02"/>
<default class="env"><geom contype="2" conaffinity="0" friction="{mu} 0.005 {crr*BALL_R}"/></default>
<default class="mech"><geom contype="2" conaffinity="0" density="0.0004" friction="{mu} 0.005 {crr*BALL_R}"/></default>
<default class="cam"><geom contype="4" conaffinity="0" density="0.0012" friction="0.2"/></default>
<default class="foot"><geom contype="0" conaffinity="4" density="0.0012" friction="0.2"/></default>
<default class="ball"><geom contype="1" conaffinity="3" condim="6" priority="1" density="0.0078" friction="{mu} 0.005 {crr*BALL_R}"/></default></default>
<worldbody>{chr(10).join(g)}
{chr(10).join(bodies)}
{chr(10).join(balls)}</worldbody><actuator>{''.join(act)}</actuator><equality>{eq}</equality></mujoco>'''
    vis['drive'] = {k: v[0] for k, v in drive.items()}; vis['nA'], vis['nB'] = nA, nB
    return xml, vis
if __name__ == '__main__':
    x, v = build(); open('../out/machine.xml', 'w').write(x); json.dump(v, open('../out/vis.json', 'w'))
    import mujoco; m = mujoco.MjModel.from_xml_string(x); print('geoms', m.ngeom, 'bodies', m.nbody)
