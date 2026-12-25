import numpy as np, json
from arch import *
import test_tip as tt, test_wave as tw
from multiprocessing import Pool
def tip(_):
    p = dict(cw=2.1, cx=6.5, rest=4, tip=32, L=27, damp=300, mu=.25, dt=2*TU, feed=1, zf=1.5, v=180); r, F, tin, tout = tt.run(p, T=17, n=9, log=True); i = 6
    t = np.array([f[0] for f in F]); a, b = next(f[0] for f in F if f[0] > tin[i] and f[1][i][0] > tt.XL-12.5), tout[i]; m = (t >= a) & (t <= b); s = (t >= a) & (t <= a+2*TU+.02)
    print('tip', r['out'], r['fell'], r['transit']); return dict(dur=b-a, p=[[round(x-a, 3), *np.round(f[1][i], 2).tolist()] for x, f in zip(t[m][::2], [F[j] for j in np.where(m)[0][::2]])], ang=[[round(x-a, 3), *np.round(F[j][2], 3).tolist()] for x, j in zip(t[s][::2], np.where(s)[0][::2])])
def wav(_):
    log = []; p = dict(inc=22, W=9, sl=8, rpm=60, ph=75, A=5, mu=.25, nb=6); 
    # follow ball 2, in steady state
    import mujoco
    s, e1, nb = tw.xml(p); m = mujoco.MjModel.from_xml_string(s); d = mujoco.MjData(m); d.ctrl[0] = 2*np.pi
    for k in range(int(12/.0005)):
        mujoco.mj_step(m, d)
        if k % 40 == 0: log.append((d.time, d.body('b2').xpos.copy(), d.joint('C').qpos[0]))
    t = np.array([l[0] for l in log]); X = np.array([l[1] for l in log]); b = np.where(X[:, 0] > e1+1)[0][0]; a = np.where(X[:b, 0] < -5.7)[0][-1]
    print('wave transit', t[b]-t[a]); return dict(dur=t[b]-t[a], q0=float(log[a][2]), p=[[round(t[j]-t[a], 3), *np.round(wframe(X[j, 0], X[j, 2])+[0, X[j, 1], 0], 2).tolist()] for j in range(a, b+1)])
if __name__ == '__main__':
    with Pool(2) as P: a = P.apply_async(tip, (0,)); b = P.apply_async(wav, (0,)); json.dump(dict(tip=a.get(), wave=b.get()), open('../out/rec.json', 'w'))
