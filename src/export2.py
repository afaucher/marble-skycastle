import json, numpy as np
from arch import *
solids(); T = dict(np.load('../out/tracks2.npz')); rec = json.load(open('../out/rec.json')); posts = json.load(open('../out/posts.json'))
def seg(p, dur): p = np.asarray(p, float); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]; return p, s/s[-1]*dur
def rc(r): a = np.array(r['p']); return a[:, 1:], a[:, 0]
def arc(cz, a0, a1, n=30): a = np.radians(np.linspace(a0, a1, n)); return np.c_[UX+UR*np.cos(a), 0*a, cz+UR*np.sin(a)]
def LL(p): return np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
def join(segs):
    out, t, st = [], 0, []
    for p, d in segs: st.append(round(t, 4)); out += [[round(float(t+x), 3), *[round(float(c), 2) for c in q]] for q, x in zip(p, d)]; t += d[-1]
    return dict(dur=float(t), p=out, st=st)
def late():          # wheel 2 runs 6 degrees behind: ball leaves with wheel 1's tooth, then settles back
    u = np.linspace(0, 9.3*TU, 60); a = 20*u/TU; a = a-6*np.clip((a-25)/16, 0, 1); th = np.radians(-90-a); return np.c_[UX+UR*np.cos(th), 0*th, UC[1]+UR*np.sin(th)], u
A = [seg(arc(UC[0], 0, 90), 4.5*TU), late(), seg(arc(UC[2], -90, 90), 9*TU), seg(T['p0'], 1.15), rc(rec['tip'])]
t = sum(d[-1] for _, d in A); per = 2*TU; A.append(seg(T['ret'][T['ret'][:, 0] > UX+UR], np.ceil((t+.7)/per)*per-t))
ts = (SE-SF)/SP*3; t1 = LL(T['p1'])/370; tw = rec['wave']['dur']; t0 = ts+t1+tw
B = [seg([[0, -SRB, SF], [0, -SRB, SE]], ts), seg(T['p1'], t1), rc(rec['wave']), seg(T['p2'], np.ceil((t0+1.6)/3)*3-t0)]
R = []
for k, c in T.items():
    l, r = railsx(k, c); n = (l-r); n[:, 2] = 0; n /= np.linalg.norm(n, axis=1)[:, None]; q = 'A' if k in ('p0', 'ret') else 'B'
    for p, rr in ((l, 1), (r, 1), (c+n*5.4+[0, 0, 1], .8), (c-n*5.4+[0, 0, 1], .8)): R.append(dict(c=q, r=rr, p=p.round(1).tolist()))
for i, z in enumerate(UC):
    a = np.radians([np.linspace(20.4, 86, 14), np.linspace(-86, -266, 26), np.linspace(-94, 82, 26)][i])
    for s in (-3, 3): q = np.c_[UX+33.3*np.cos(a), 0*a+s*1.4, z+33.3*np.sin(a)]; q = np.r_[[q[0]+[5, 0, -5]], q] if i == 0 else q; R.append(dict(c='A', r=1, p=q.round(1).tolist()))
for s in (-1, 1):
    for z in (-3, 2, 7): R.append(dict(c='B', r=.8, p=[(wframe(x, z)+[0, s*5.2, 0]).round(1).tolist() for x in (-10, (WN-1)*WW+6)]))
    R.append(dict(c='B', r=1, p=[[s*5.4, -16, SF-3], [s*5.4, -16, SF+2.5], [s*4, -16, SF+14], *[[s*(4-w/(np.pi/2)), -16-3*(1-np.cos(w)), SE-7+3*np.sin(w)] for w in np.linspace(0, np.pi/2, 9)]]))
    for h in (-5, -1, 3): R.append(dict(c='B', r=.8, p=[[s*5.2, -14.4, SE+h], [s*5.2, -22, SE+h-.4]]))
    R.append(dict(c='B', r=.8, p=[[s*5.2, -21, SE-5.6], [s*5.2, -21, SE+3]]))
    for dx in (2.5, -1, -4.5): R.append(dict(c='A', r=.8, p=[[UX+UR-dx, s*5.2, UC[0]-3], [UX+UR-dx, s*5.2, UC[0]+17]]))
HP = [[[-125, -70], [-66, -70], [-66, -48], [-107, -48], [-107, -24], [-125, -24]]]+[[[a, c], [a, d], [b, d], [b, c]] for a, b, c, d in HO[2:]]
D = dict(holes=HP, cad=json.load(open('../out/cad.json')), S=S, R=R, posts=posts, A=join(A), B=join(B), TU=TU, per=per, TB=3, ang=rec['tip']['ang'], q0=rec['wave']['q0'], UC=UC, UX=UX, UR=UR, UN=UN,
  scr=dict(zb=SF-5.5, zt=SE-1.5, p=SP, sf=SF), wave=dict(x=WAX.tolist(), inc=float(INC), A=WA, W=WW, n=WN, ph=WPH, rc=WRC, H=WH, y=WY, sl=30), arm=dict(XL=XL, XR=XR, ZT=ZT, DZ=DZ, n=NARM, L=27))
n = lambda o: o.item() if hasattr(o, 'item') else o
print('balls', round(D['A']['dur']/per), round(D['B']['dur']/3), 'tracks', {k: round(LL(v)) for k, v in T.items()}, 'per lap s', round(D['A']['dur'], 1), round(D['B']['dur'], 1), 'gears', sum(s['t'] == 'gear' for s in S))
h = open('page2.html').read().replace('/*DATA*/null', json.dumps(D, separators=(',', ':'), default=n)); open('../pub/index.html', 'w').write(h); print(len(h)//1000, 'KB')
