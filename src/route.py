"""Search height profiles so stacked tracks never foul each other."""
import numpy as np, json, sys
from layout import *
HX, VZ = 9.5, 10.5     # if closer than HX in plan, need VZ in height
b, ub = braid_plan(); r, ur = ring_plan(); ret, uret = return_plan()
print('lengths braid %.0f ring %.0f return %.0f' % (ub[-1], ur[-1], uret[-1]))
kb=np.abs(curvature(b));print('min radius braid %.1f ring %.1f ret %.1f'%(1/kb.max(),1/np.abs(curvature(r)).max(),1/np.abs(curvature(ret)).max()))
def near(a, b, ua=None, self_=False):
    d = np.linalg.norm(a[:, None]-b[None], axis=2)
    m = d < HX
    if self_: m &= (ua[None]-ua[:, None]) > 45
    return np.argwhere(m)
nbb = near(b, b, ub, True); nbr = near(b, r); nbt = near(b, ret); nrt = near(r, ret)
K = 34
kn = np.linspace(0, ub[-1], K+1)
def prof(slopes, u, kn, z0, z1):
    z = np.r_[0, np.cumsum(slopes*np.diff(kn))]; z = z/z[-1]*(z0-z1)
    return np.interp(u, kn, z0-z)
def heights(x):
    sb, s1, s2, st, e = x[:K], x[K:K+6], x[K+6:K+12], x[K+12:K+16], x[K+16:]
    zb = prof(sb, ub, kn, SEXIT, SZ0+2.0)
    top = 191.0; d1b = top-2*DRP
    k6 = np.linspace(0, ur[-1], 7)
    z1 = prof(s1, ur, k6, d1b, d1b-e[0]); d2b = z1[-1]-2*DRP
    z2 = prof(s2, ur, k6, d2b, d2b-e[1]); d3b = z2[-1]-2*DRP
    zt = prof(st, uret, np.linspace(0, uret[-1], 5), d3b, UZ0+.3)
    return zb, z1, z2, zt
def cost(x):
    zb, z1, z2, zt = heights(x); c = 0; w = 1e9
    for (za, zc, p) in ((zb, zb, nbb), (zb, z1, nbr), (zb, z2, nbr), (zb, zt, nbt), (z1, zt, nrt), (z2, zt, nrt)):
        if len(p) == 0: continue
        g = np.abs(za[p[:, 0]]-zc[p[:, 1]]); w = min(w, g.min()); v = np.clip(VZ-g, 0, None); c += (v**2).sum()
    lo, hi = .022, .115
    c += 4e5*(np.clip(.05+np.gradient(zb, ub), 0, None)[ub > ub[-1]-130]**2).sum()
    for z, u in ((zb, ub), (z1, ur), (z2, ur), (zt, uret)):
        s = -np.gradient(z, u); c += 4e5*((np.clip(lo-s, 0, None)**2).sum()+(np.clip(s-hi, 0, None)**2).sum())
    return c, w
def anneal(seed):
    rng = np.random.default_rng(seed)
    x = np.r_[np.ones(K+16), 18+rng.uniform(-4, 4), 18+rng.uniform(-4, 4)]*np.r_[rng.uniform(.6, 1.6, K+16), 1, 1]
    c, w = cost(x); T = 3000.
    for it in range(14000):
        y = x.copy(); i = rng.integers(len(x)+6)
        i = K+16+i % 2 if i >= len(x) else i
        if i >= K+16: y[i] = np.clip(y[i]+rng.normal(0, 1), 11, 26)
        else: y[i] = np.clip(y[i]*np.exp(rng.normal(0, .3)), .2, 5)
        cy, wy = cost(y)
        if cy < c or rng.random() < np.exp((c-cy)/T): x, c, w = y, cy, wy
        T = max(.05, T*.9993)
    print(seed, 'cost %.1f min vertical gap %.2f' % (c, w), 'loop drops', x[-2:].round(1), flush=True)
    return c, list(x)
from multiprocessing import Pool
with Pool(4) as pool: res = pool.map(anneal, range(int(sys.argv[1]) if len(sys.argv) > 1 else 8), chunksize=1)
best = min(res, key=lambda r: r[0]); best = (best[0], np.array(best[1]))
zb, z1, z2, zt = heights(best[1])
np.savez('../out/route.npz', braid=np.c_[b, zb], ring1=np.c_[r, z1], ring2=np.c_[r, z2], ret=np.c_[ret, zt])
print('best', best[0])
