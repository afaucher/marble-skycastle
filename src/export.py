import json, numpy as np
from build import build, Q
from layout import *
xml, v = build(); T = 60/(4*UN); TB = 2.5
def seg(p, dur): p = np.asarray(p, float); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]; return p, s/s[-1]*dur
def arc(cx, cz, R, a0, a1, n=30): a = np.radians(np.linspace(a0, a1, n)); return np.c_[cx+R*np.cos(a), 0*a, cz+R*np.sin(a)]
def join(segs):
    out, t = [], 0
    for p, d in segs: out += [[round(t+x, 3), *np.round(q, 2)] for q, x in zip(p, d)]; t += d[-1]
    return dict(dur=t, p=[[float(x) for x in r] for r in out])
def L(p): return np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
def up(x, P=T): return np.ceil(x/P)*P
w = v['wave']; db = [Q['ring1'][0, 2], Q['ring2'][0, 2], Q['ret'][0, 2]]; zw = w['top']+BALL_R-WA+.3; x0, x1 = w['px'][0]-6, w['px'][-1]+6; V = 95
A = [seg(arc(UX, UC[0], URP, -90, -270), 9*T), seg(arc(UX, UC[1], URP, -90, 90), 9*T), seg(arc(UX, UC[2], URP, -90, -270), 9*T)]
A += [seg([[UX, 0, UTOP], [x0, 0, zw+.8]], up(.6))]; tw = (x1-x0)/(WL/T); A += [seg([[x0, 0, zw], [x1, 0, zw]], tw)]
A += [seg([[x1, 0, zw], [DX, 0, db[0]+2*DRP]], up(tw+.4)-tw)]
for i, k in enumerate(('ring1', 'ring2', 'ret')): A += [seg(arc(DX, db[i]+DRP, DRP, 90, -90), DN/2*T)]; r = up(L(Q[k])/V+DN/2*T)-DN/2*T; A += [seg(Q[k], r)]
b = Q['braid']; zf, ze = b[-1, 2], b[0, 2]; n = (ze-zf)/SPITCH*TB; r = up(L(b)/V+n, TB)-n
B = [seg([[0, -SRB, zf], [0, -SRB, ze]], n), seg(np.r_[[[0, -SRB, ze]], b, [[0, -SRB, zf]]], r)]
v.pop('tracks'); v.update(T=T, TB=TB, pathA=join(A), pathB=join(B), UC=UC, db=db, x0=x0, zf=float(zf), L=WL)
for q in v['rails']: q['p'] = [[round(float(c), 1) for c in p] for p in q['p']]
print('track lengths: A %.0f  B %.0f; balls A %d B %d' % (sum(L(p) for p, _ in A), sum(L(p) for p, _ in B), round(v['pathA']['dur']/T), round(v['pathB']['dur']/TB)))
json.dump(v, open('../view/m.json', 'w'), separators=(',', ':'), default=float)
h = open('page.html').read().replace('/*DATA*/null', open('../view/m.json').read()); open('../view/index.html', 'w').write(h); print(len(h)//1000, 'KB')
