"""Place support posts so every track is held at least every ~90 mm and no post touches anything."""
import numpy as np, json
from arch import *
T = dict(np.load('../out/tracks2.npz')); solids(); MV = sweep(); R = 1.8
allp = np.vstack([T[k] for k in T]); own = np.concatenate([[k]*len(T[k]) for k in T]); idx = np.concatenate([np.arange(len(T[k])) for k in T])
C = []
for k in T:
    P = T[k]; t = np.gradient(P[:, :2], axis=0); t /= np.linalg.norm(t, axis=1)[:, None]; n = np.c_[-t[:, 1], t[:, 0]]
    for i in range(4, len(P)-4, 2):
        for s in (-1, -.9, 0, .9, 1): C.append((*(P[i, :2]+s*n[i]*10.6), P[i, 2]-6))
C = np.array(C)
D = np.linalg.norm(C[:, None, :2]-allp[None, :, :2], axis=2)
good = []
for c, d in zip(C, D):
    if not(BX0+3 < c[0] < BX1-3 and BY0+3 < c[1] < BY1-3): continue
    if np.any((d < 8.6) & (allp[:, 2]-6.5 < c[2]) & ~((d < 1.) & (np.abs(allp[:, 2]-6-c[2]) < 1.))): continue
    if any(a-3 < c[0] < b+3 and e-3 < c[1] < f+3 for a, b, e, f in HO): continue
    q = np.c_[np.full(40, c[0]), np.full(40, c[1]), np.linspace(1, c[2]-1, 40)]
    if min(min(sdf(o, q).min() for o in S if o.get('role') != 'deck'), min(sdf(o, q).min() for o in MV)) < R+1: continue
    br = [(own[j], idx[j]) for j in np.where((d < 11.2) & (allp[:, 2]-6 <= c[2]+.5))[0]]
    seg = {}
    for k, j in br: seg.setdefault((k, j//12), (k, j, d[(own == k) & (idx == j)][0]))
    good.append((c, list(seg.values())))
print('candidates', len(C), 'clear', len(good))
need = {k: np.ones(len(T[k]), bool) for k in T}; chosen = []
for k in T: need[k][:6] = need[k][-6:] = False
while len(chosen) < 34:
    def gain(g): return sum(need[k][max(0, j-22):j+23].sum() for k, j, _ in g[1])
    G = [gain(g) for g in good]; b = int(np.argmax(G))
    if G[b] < 12: break
    chosen.append(good[b])
    for k, j, _ in good[b][1]: need[k][max(0, j-22):j+23] = False
print('posts', len(chosen), 'unsupported samples', {k: int(v.sum()) for k, v in need.items()})
for k, v in need.items():
    if v.any(): print(k, 'free', T[k][v][[0, -1]].round(0).tolist())
json.dump([dict(p=c.round(2).tolist(), arms=[[*T[k][j].round(2).tolist()] for k, j, _ in a]) for c, a in chosen], open('../out/posts.json', 'w'))
