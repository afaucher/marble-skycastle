"""Parametric layout of the marble machine. Units: mm, g, s. X right, Y back, Z up."""
import numpy as np
from scipy.interpolate import CubicSpline

BALL_R = 4.0            # 8 mm steel bearing ball
RAIL_R = 1.0            # 2 mm rail
GAUGE  = 3.0            # half distance between rail centres
DROP   = 4.0            # rail centre sits this far under ball centre (3-4-5 triangle)
LAPS = 3
# ---- up wheels (left): three tangent star wheels, ball rides an S
UX, URP, UN, UZ0 = -72.0, 30.0, 18, 14.0
UC = [UZ0+URP*(2*i+1) for i in range(3)]
UTOP = UZ0+6*URP        # 194
# ---- down wheels (right): three separate star wheels
DX, DRP, DN = 72.0, 22.0, 13
# ---- screw
SRB, SPITCH, SFW = 13.0, 20.0, 12.0   # ball-centre radius, pitch, flight wire radius
SZ0 = 16.0
SEXIT = 153.0
# ---- wave
WP, WL, WA = 6.0, 48.0, 4.0           # piston pitch, wavelength, amplitude
WX0, WN = -36.0, 13                   # first piston, count (re-set in build)

def spline(pts, t0=None, t1=None, n=None, ds=2.0):
    """smooth plan curve through pts; optional unit end tangents"""
    p = np.asarray(pts, float)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1)**0.75)]
    s *= np.linalg.norm(np.diff(p, axis=0), axis=1).sum()/s[-1]
    bc = [(1, np.array(t0, float)) if t0 is not None else (2, np.zeros(2)),
          (1, np.array(t1, float)) if t1 is not None else (2, np.zeros(2))]
    cs = CubicSpline(s, p, bc_type=bc)
    q = cs(np.linspace(0, s[-1], 4000))
    L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    m = n or int(L[-1]/ds)+1
    u = np.linspace(0, L[-1], m)
    return np.c_[np.interp(u, L, q[:, 0]), np.interp(u, L, q[:, 1])], u

def rails(c, gauge=GAUGE, drop=DROP):
    t = np.gradient(c[:, :2], axis=0); t /= np.linalg.norm(t, axis=1)[:, None]
    nrm = np.c_[-t[:, 1], t[:, 0], np.zeros(len(t))]
    d = np.array([0, 0, drop])
    return c+nrm*gauge-d, c-nrm*gauge-d

def curvature(c):
    d1 = np.gradient(c[:, :2], axis=0); d2 = np.gradient(d1, axis=0)
    return (d1[:, 0]*d2[:, 1]-d1[:, 1]*d2[:, 0])/np.linalg.norm(d1, axis=1)**3

def ring_plan(yb=27, yf=-27, xl=-27):
    return spline([(DX, 0), (48, 5), (22, yb*.88), (0, yb), (-20, yb*.68), (xl, 0),
                   (-20, yf*.68), (0, yf), (22, yf*.88), (48, -5), (DX, 0)], (-1, 0), (1, 0))

def braid_plan(laps=LAPS, yw=24, ys=44, xl=-119, xr=111):
    # one lap: front-left, left end, back-left, front of screw, back-right, right end, front-right, behind screw
    pts = [(0, -SRB-2.5), (0, -SRB-13), (-22, -ys+2)]
    lap = [(-72, -yw), (-104, -yw*.8), (xl, 0), (-104, yw*.8), (-72, yw), (-34, 0), (0, -ys),
           (34, 0), (72, yw), (98, yw*.8), (xr, 0), (98, -yw*.8), (72, -yw), (34, 0), (0, ys), (-34, 0)]
    for i in range(laps):
        pts += lap if i < laps-1 else lap[:-3]
    pts += [(48, -ys+6), (18, -ys-6), (0, -SRB-12), (0, -SRB-1.8)]
    return spline(pts, (0, -1), (0, 1))

def return_plan():
    return spline([(DX, 0), (46, 6), (22, 26), (0, 30), (-22, 26), (-46, 6), (UX, 0)], (-1, 0), (-1, 0))
