import numpy as np, sys
from arch import *
from multiprocessing import Pool
PL = plans(); K = ['p1', 'p2', 'p0', 'ret']; ea, eb = ends()
Z = dict(p1=(SE, ea[2]), p2=(eb[2], SF), p0=(UTOP, ZT+1.5), ret=(ZB-2., UZ+UR))
HX, VZ, LO, HI = 11., 11., .05, .13
kn = {k: np.linspace(0, PL[k][1][-1], max(4, int(PL[k][1][-1]/45))+1) for k in K}; off = np.cumsum([0]+[len(kn[k])-1 for k in K])
pairs = []
for i, a in enumerate(K):
    for b in K[i:]:
        A, ua = PL[a]; B, ub = PL[b]; m = np.linalg.norm(A[:, None]-B[None], axis=2) < HX
        if a == b: m &= (ub[None]-ua[:, None]) > 45
        q = np.argwhere(m)
        if len(q): pairs.append((a, b, q))
def H(x):
    o = {}
    for i, k in enumerate(K):
        s = x[off[i]:off[i+1]]; z = np.r_[0, np.cumsum(s*np.diff(kn[k]))]; o[k] = np.interp(PL[k][1], kn[k], Z[k][0]-z/z[-1]*(Z[k][0]-Z[k][1]))
    return o
def cost(x):
    h = H(x); c = 0; w = 99
    for a, b, q in pairs:
        g = np.abs(h[a][q[:, 0]]-h[b][q[:, 1]]); w = min(w, g.min()); c += (np.clip(VZ-g, 0, None)**2).sum()
    for k in K: s = -np.gradient(h[k], PL[k][1]); c += 4e5*((np.clip(LO-s, 0, None)**2).sum()+(np.clip(s-HI, 0, None)**2).sum())
    return c, w
def ann(seed):
    r = np.random.default_rng(seed); x = r.uniform(.6, 1.6, off[-1]); c, w = cost(x); T = 2000.
    for it in range(12000):
        y = x.copy(); i = r.integers(len(x)); y[i] = np.clip(y[i]*np.exp(r.normal(0, .3)), .2, 5); cy, wy = cost(y)
        if cy < c or r.random() < np.exp((c-cy)/T): x, c, w = y, cy, wy
        T = max(.05, T*.9992)
        if c < .5: break
    return c, w, list(x)
if __name__ == '__main__':
    if 'check' in sys.argv: T = dict(np.load('../out/tracks2.npz'))
    else:
     for k in K: print(k, 'length %.0f drop %.0f mean slope %.3f min radius %.0f' % (PL[k][1][-1], Z[k][0]-Z[k][1], (Z[k][0]-Z[k][1])/PL[k][1][-1], 1/np.abs(curvature(PL[k][0]))[3:-3].max()))
     with Pool(3) as p: R = p.map(ann, range(4), chunksize=1)
     print([(round(r[0], 1), round(r[1], 1)) for r in R]); c, w, x = min(R, key=lambda r: r[0]); h = H(np.array(x))
     T = {k: np.c_[PL[k][0], h[k]] for k in K}; np.savez('../out/tracks2.npz', **T)
     for k in K: s = -np.gradient(h[k], PL[k][1]); print(k, 'slope %.3f..%.3f' % (s.min(), s.max()))
    solids()
    for tag, L in (('fixed', S), ('moving', sweep())):
        for o in L:
            if o.get('role') == 'deck': continue
            for k in K:
                P = T[k][8:-8]; l, rr = (q[8:-8] for q in railsx(k, T[k])); d = min(sdf(o, P).min()-4, sdf(o, l).min()-1, sdf(o, rr).min()-1)
                if d < 1: j = np.argmin(np.minimum(np.minimum(sdf(o, P)-4, sdf(o, l)-1), sdf(o, rr)-1)); print('CLASH' if d < 0 else 'tight', tag, o['t'], o.get('role', o.get('tag')), o.get('name', ''), np.round(o.get('c', o.get('a')), 0), k, 'gap %.1f' % d, 'at', P[j].round(0))
