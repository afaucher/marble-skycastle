"""Architecture v2: one motor in the base, geared to everything. mm. X right, Y back, Z up, deck top z=0."""
import numpy as np, json
from layout import spline, rails, curvature
# ---- shared numbers
UX, UR, UN, UZ = -72., 30., 18, 14.
UC = [UZ+UR*(2*i+1) for i in range(3)]; UTOP = UZ+6*UR
SX, SRB, SP, SF, SE = 0., 13., 20., 32., 152.        # screw: ball radius, pitch, feed height, exit height
LZ = -18.                                            # line shaft height, along X at y=0
INC = np.radians(22); WA, WW, WN, WPH, WY = 5., 9., 22, 75, -57.
WRC, WH = WA+3.5, 14.; WAX = np.array([-78., 11.2])  # cam axis under piston 0
XL, XR, ZT, DZ, NARM = 64., 100., 181., 31., 4
MOT = dict(nl=10500., v=8., kn=(10500-6900)/.49)   # LA024 datasheet: no-load rpm, volts, rpm lost per N.mm
GBX = 26/8*36/9*28/16*28/14                         # tooth counts measured in Bambu's CAD
RPM = dict(motor=60*GBX*42/12, line=60., up=60*2/18*34/60, screw=20., cam=60.)
ZB = ZT-NARM*DZ
TU = 60/(RPM['up']*UN)
ux, uz = np.array([np.cos(INC), np.sin(INC)]), np.array([-np.sin(INC), np.cos(INC)])
def wframe(x, z): p = WAX+ux*x+uz*(z+WRC+WH); return np.array([p[0], WY, p[1]])      # test_wave frame -> world
# ---- plans
def lane(pts, a, b): return spline(pts, a, b)
def plans():
    lap = [(24, -14), (28, 0), (20, 20), (0, 27), (-20, 17), (-28, 0), (-39, -15), (-72, -24), (-104, -18), (-115, 0), (-104, 21), (-72, 31), (-46, 25), (-31, 8), (-20, -19), (0, -29)]
    p1 = [(0, -15.5), (4, -25), (14, -27)]+lap*2+[(24, -16), (29, 0), (20, 20), (0, 27), (-36, 31), (-72, 32), (-104, 24), (-117, 0), (-119, -28), (-112, -48), (-99, -57)]
    r = [(123, 0), (113, 22), (82, 30), (52, 22), (41, 0), (52, -22), (82, -29), (113, -22)]
    p2 = [(94, -57), (112, -48), (122, -27)]+r*3+r[:5]+[(36, -19), (18, -33), (3, -28), (0, -15)]
    p0 = [(UX, 0), (-88, 0), (-99, -6), (-101, -17), (-91, -26), (-74, -26), (-54, -20), (-34, -11), (-12, -3), (10, 0), (36, 0), (XL-12.5, 0)]
    pr = [(XL-13, 0), (32, 16), (12, 28), (-6, 26), (-19, 13), (-29, 2), (-36, 0), (UX+28, 0)]
    return dict(p1=lane(p1, (0, -1), (1, 0)), p2=lane(p2, (1, 0), (0, 1)), p0=lane(p0, (-1, 0), (1, 0)), ret=lane(pr, (-1, 0), (-1, 0)))
GB = {0: (11, 18), 1: (-7, 7), 2: (-16, 14)}     # heights of the guide brackets on each wheel
def railsx(k, c):
    """Rails of a track; the top track starts 1.3 mm wider so it straddles the grooved wheel rim."""
    l, r = rails(c)
    if k == 'p0':
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]; g = 3+1.3*np.clip((26-s)/6, 0, 1); d = l-r; d[:, 2] = 0; d /= np.linalg.norm(d, axis=1)[:, None]
        m = np.c_[c[:, :2], c[:, 2]-np.sqrt(25-g**2)]; l, r = m+d*g[:, None], m-d*g[:, None]
    return l, r
zin = wframe(-WW/2-1.2, 0)[2]; 
def ends():
    a = wframe(-WW/2-1.2, -WA+2.3+1+4.3); b = wframe((WN-1)*WW+WW/2+1.2, WA-2.3-2.4+4.3)
    return a, b
# ---- solids, one list used for drawing AND clearance checks
S = []; CADBOX = []; MY = 21.6
def box(role, c, s, ry=0., **k): S.append(dict(t='box', role=role, c=[float(v) for v in c], s=[float(v) for v in s], ry=float(ry), **k))
def cyl(role, a, b, r, **k): S.append(dict(t='cyl', role=role, a=[float(v) for v in a], b=[float(v) for v in b], r=float(r), **k))
def brg(c, ax): S.append(dict(t='brg', role='bearing', c=[float(v) for v in c], ax=ax))   # 609: 9 x 24 x 7
def gear(name, c, ax, N, w, kind='spur', m=1., **k): S.append(dict(t='gear', role='power', name=name, c=[float(v) for v in c], ax=ax, N=N, w=float(w), kind=kind, m=m, **k))
HO = [(-125, -107, -48, -24), (-125, -66, -70, -48), (-92, -52, -6, 23), (-15, 15, -15, 15), (59, 67, -12, 12), (15, 28, -63, -51)]   # deck openings (x0, x1, y0, y1)
BX0, BX1, BY0, BY1, BZ = -126., 128., -77., 49., -38.
def solids():
    S.clear()
    # base tray: floor, corner posts, clear deck
    box('frame', ((BX0+BX1)/2, (BY0+BY1)/2, BZ-1.5), (BX1-BX0, BY1-BY0, 3))
    for x in (BX0+4, BX1-4):
        for y in (BY0+4, BY1-4): box('frame', (x, y, BZ/2-1), (8, 8, -BZ-2))
    box('deck', ((BX0+BX1)/2, (BY0+BY1)/2, -1.5), (BX1-BX0, BY1-BY0, 3))
    # line shaft + bearings
    cyl('power', (-123, 0, LZ), (66, 0, LZ), 2.5, spin='line')
    for x in (-107, -52, 53): box('frame', (x, 0, (BZ+LZ+6)/2), (4, 12, LZ+6-BZ))
    for x in (-38, 34):                     # 609 seats, shaft stepped up to 9 mm
        brg((x, 0, LZ), 'x'); cyl('power', (x-5, 0, LZ), (x+5, 0, LZ), 4.5, spin='line'); box('hub', (x, 0, (BZ+LZ+14)/2), (9, 28, LZ+14-BZ))
    # CyberBrick motor + gearbox (real CAD, drawn by cad.py), then 12:42 at module 0.8
    gear('mp', (63, MY, LZ), 'x', 12, 5, m=.8); gear('mg', (63, 0, LZ), 'x', 42, 5, m=.8)
    for y in (-14, 26): box('frame', (76, y, (BZ+LZ-11)/2), (18, 8, LZ-11-BZ))   # cradle under the gearbox
    CADBOX.clear(); CADBOX.extend([('gearbox', [67, -22, -29], [85, 32.6, -7])])
    box('elec', (45, 43.5, -33), (12, 11, 6), name='usb')          # USB-C power board, set to 9 V, socket through the back edge
    # screw: pinion + crown 12:36
    gear('sp', (18, 0, LZ), 'x', 12, 7); gear('sc', (0, 0, LZ+6), 'z', 36, 4, 'crown')
    cyl('power', (0, 0, -12), (0, 0, SF-7), 4.5, spin='screw'); brg((0, 0, 2.5), 'z')   # ends above the line shaft
    cyl('hub', (0, 0, -3), (0, 0, 6.5), 14)
    # up wheels: 2-start worm : 18T, then 34T : 60T
    S.append(dict(t='worm', role='power', name='w', c=[UX, 0., LZ], L=20., r=6.))
    gear('wg', (UX, 0, LZ+15), 'y', 18, 7, 'wormwheel'); gear('ud', (UX, 10.5, LZ+15), 'y', 34, 5)
    cyl('power', (UX, -5, LZ+15), (UX, 22, LZ+15), 2, spin='wg')
    for i, z in enumerate(UC): gear('u%d' % (i+1), (UX, 10.5, z), 'y', 60, 5, web=1); cyl('power', (UX, -4, z), (UX, 22, z), 2.5, spin='u%d' % (i+1))
    box('frame', (UX, 18.2, (BZ+UTOP-8)/2), (13, 4, UTOP-8-BZ))
    for i, z in enumerate(UC): 
        cyl('frame', (UX, 16.2, z), (UX, 20.2, z), 9)
        s = 1 if i % 2 == 0 else -1
        for dz in GB[i]:                    # arms carrying the guide rails
            xr = UX+s*np.sqrt(35.6**2-dz**2); box('frame', ((UX+xr)/2, 18.2, z+dz), (abs(xr-UX)+3, 4, 4)); box('frame', (xr+s*1.5, 8.4, z+dz), (3, 23.6, 4))
    # cam drive: three level gears, the last meshing side by side with an 11+11 degree crossed helical on the camshaft
    xg = -115.; HR = 20/2/np.cos(np.radians(11)); zs = WAX[1]-(WAX[0]-xg)*np.tan(INC)
    a = np.array([0., LZ]); b = np.array([WY+2*HR, zs]); L = np.linalg.norm(b-a); d = (b-a)/L; n = np.array([-d[1], d[0]]); n *= np.sign(n[1])
    p1 = (a+b)/2-n*np.sqrt(20**2-(L/2)**2)
    gear('c0', (xg, 0, LZ), 'x', 20, 6); gear('c1', (xg, *p1), 'x', 20, 6)
    gear('c2', (xg, *b), 'x', 20, 6, 'helix', m=1/np.cos(np.radians(11))); gear('c3', (xg, WY, zs), 'c', 20, 6, 'helix', m=1/np.cos(np.radians(11)))
    for q in (p1, b): cyl('steel', (-121, *q), (-109, *q), 1)
    for q in (p1, b):
        for x in (-119.8, -110.2): box('frame', (x, q[0], (BZ+q[1]+3)/2), (2.4, 6, q[1]+3-BZ))
    G = np.array([xg, zs]); q0 = G-ux*9; q1 = WAX+ux*((WN-1)*WW+17)
    cyl('power', (q0[0], WY, q0[1]), (q1[0], WY, q1[1]), 3.5, spin='cam')
    # camshaft bearings: 609 at the top, printed bushings below, open half-round cradle in the middle (nothing above the shaft centreline)
    e = WAX+ux*((WN-1)*WW+13); brg((e[0], WY, e[1]), 'c'); f = e-ux*3.5; f = e+ux*4.6
    cyl('power', (e[0]-4*ux[0], WY, e[1]-4*ux[1]), (e[0]+4*ux[0], WY, e[1]+4*ux[1]), 4.5, spin='cam')
    box('hub', (e[0], WY, e[1]), (8, 27, 27), -INC); box('frame', (e[0]+4, WY, (e[1]-10)/2), (8, 20, e[1]-10))
    e = G-ux*7; box('frame', (e[0], WY, e[1]-13), (3, 9, 34), -INC)
    e = WAX+ux*(-9); box('frame', (e[0], WY, e[1]-9), (4, 11, 28), -INC)
    mid = WAX+ux*(10.5*WW); l = (mid[1]+2)/np.cos(INC); cc = mid-uz*l/2; box('frame', (cc[0], WY, cc[1]), (3, 10, l), -INC)
    # piston guide plates on legs
    g = WAX+ux*((WN-1)*WW/2)+uz*20.2
    for s in (-1, 1): box('guide', (g[0], WY+s*5.6, g[1]), ((WN-1)*WW+18, 2, 6), -INC)
    for xx in (-7.5, (WN-1)*WW+7.5):
        p = WAX+ux*xx+uz*20.2
        for s in (-1, 1): box('frame', (p[0], WY+s*16, (p[1]+3)/2), (4, 4, p[1]+3)); box('frame', (p[0], WY+s*11.6, p[1]), (4, 12, 4))
    # screw top bearing on a rear post
    box('frame', (0, 43, 84), (8, 6, 168)); box('frame', (0, 20, 169), (8, 52, 6)); cyl('frame', (0, 0, 166), (0, 0, 172), 8); cyl('power', (0, 0, SE), (0, 0, 172), 3, spin='screw')
    # holders for the straight end of the top track
    cyl('frame', (0, 0, 171), (0, 0, 180), 1.8); cyl('frame', (0, -4, 179.8), (0, 4, 179.8), 1)
    cyl('frame', (48.5, -4, ZT-4), (48.5, 8.2, ZT-4), 1); cyl('frame', (48.5, 8.2, ZT-4), (62, 8.2, ZT), 1)
    # tipping-arm tower
    box('frame', ((XL+XR)/2, 13, (ZT+8)/2), (10, 7, ZT+8))
    for i in range(NARM):
        s = 1 if i % 2 == 0 else -1; x = XL if s > 0 else XR; z = ZT-i*DZ
        w = x+s*9                # fork: 2 x 12 dowel held at both ends, arm boss turns between the plates
        box('frame', ((w+(XL+XR)/2)/2, 13, z), (abs(w-(XL+XR)/2), 12, 7))
        for y in (8.2, 17.8): box('frame', (x+s*3, y, z+.5), (13, 2.4, 7))
        cyl('steel', (x, 7, z), (x, 19, z), 1)
    for i in range(1, NARM+1):                  # backstops that turn the ball onto the next arm
        x = XR+12.5 if i % 2 else XL-12.5; z = ZT-i*DZ
        for y in (-2.5, 2.5): cyl('steel', (x, y, z+4), (x, y, z+26), 1)
        box('frame', (((XL+XR)/2+x)/2, 10.5, z+15), (abs(x-(XL+XR)/2)+2, 3, 4)); box('frame', (x+(.4 if i % 2 else -.4), 4.2, z+15), (2, 15, 4))
    for s in (-1, 1):
        cyl('steel', (XR+8, s*3, ZB+1), (XL-13, s*3, ZB-6), 1); cyl('steel', (XR+8, s*5.4, ZB+7), (XL-13, s*5.4, ZB), .8)
        cyl('steel', (s*5.5, -SRB-3, 0), (s*5.5, -SRB-3, SF-3), 1)
    box('frame', ((XL+XR)/2, 8, ZB-7), (8, 16, 4))
    for n in (0, 4, 8, 13, 17, 21):             # rail holders on the piston guide
        p = WAX+ux*n*WW+uz*26.5
        for s in (-1, 1): box('guide', (p[0], WY+s*6.4, p[1]), (3, 1.4, 9), -INC)
def sweep():                                    # moving parts as swept volumes, for clearance only
    M = [dict(t='cyl', a=[UX, -3, z], b=[UX, 3, z], r=26.1, tag='hub') for z in UC]
    M += [dict(t='cyl', a=[UX, -1.6, z], b=[UX, 1.6, z], r=UR+2.2 if z == UC[0] else UR-.2, tag='teeth') for z in UC]
    M += [dict(t='cyl', a=[0, 0, SF-9], b=[0, 0, SE+2], r=13, tag='screw')]
    a, b = WAX-ux*3, WAX+ux*((WN-1)*WW+3); M += [dict(t='cyl', a=[a[0], WY, a[1]], b=[b[0], WY, b[1]], r=WRC+WA, tag='cams')]
    M += [dict(t='box', c=[(XL+XR)/2, 0, ZT-DZ*1.5-3], s=[XR-XL+24, 13, DZ*3+38], ry=0, tag='arms'), dict(t='box', c=[(XL+XR)/2, 11.5, ZT-DZ*1.5], s=[XR-XL+10, 11, DZ*3+14], ry=0, tag='links')]
    return M
def gax(o): return np.array(dict(x=(1.,0,0),y=(0,1.,0),z=(0,0,1.),c=(np.cos(INC),0,np.sin(INC)))[o['ax']])
def sdf(o, p):
    if o['t'] in ('cyl', 'gear', 'worm'):
        if o['t'] == 'gear':
            u = gax(o)*o['w']/2; a, b = np.array(o['c'], float)-u, np.array(o['c'], float)+u; r = (o['N']/2+1)*o['m']
        elif o['t'] == 'worm': a = np.array(o['c'])-[o['L']/2, 0, 0]; b = np.array(o['c'])+[o['L']/2, 0, 0]; r = 7
        else: a, b, r = np.array(o['a'], float), np.array(o['b'], float), o['r']
        L = np.linalg.norm(b-a); u = (b-a)/L; t = (p-a)@u; rad = np.linalg.norm(p-a-t[:, None]*u, axis=1); q = np.c_[rad-r, np.abs(t-L/2)-L/2]
    elif o['t'] == 'box':
        d = p-np.array(o['c']); c, s = np.cos(o['ry']), np.sin(o['ry']); x = d[:, 0]*c-d[:, 2]*s; z = d[:, 0]*s+d[:, 2]*c
        q = np.abs(np.c_[x, d[:, 1], z])-np.array(o['s'])/2
    elif o['t'] == 'brg': return sdf(dict(t='cyl', a=np.array(o['c'])-gax(o)*3.5, b=np.array(o['c'])+gax(o)*3.5, r=12.), p)
    else: return np.full(len(p), 99.)
    return np.linalg.norm(np.clip(q, 0, None), axis=1)+np.clip(q.max(1), None, 0)
