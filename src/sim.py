import mujoco, numpy as np, json, sys, time
from build import build
from layout import *
def phases(m, d):
    """set start angles: star wheels share pockets at every tangent point"""
    # pocket world angle = a_local - q (q about +Y). Wheels 1,3 clockwise, wheel 2 counter.
    p = 2*np.pi/UN
    q = {'U1': -np.pi/2, 'U2': np.pi/2, 'U3': -np.pi/2}   # U1 pocket at top, U2 pocket at bottom, ...
    q['U3'] = np.pi/2+0.0                                    # pocket at bottom where U2 has one at top?
    # U2: pocket at bottom at t0; at its top the pocket offset is half a pitch (odd N) -> U3 bottom shifts equally
    q['U3'] = np.pi/2
    for k, v in q.items(): d.joint(k).qpos[0] = v
def run(T=30, fps=30, quiet=False, **kw):
    xml, vis = build(**kw); m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m); phases(m, d)
    names = [m.actuator(i).name for i in range(m.nu)]
    d.ctrl[:] = [vis['drive'][n] for n in names]
    # settle pistons on cams
    for i in range(len(vis['wave']['px'])): d.joint('P%d' % i).qpos[0] = WA+.0
    nb = vis['nA']+vis['nB']; bid = [m.body('a%d' % i).id for i in range(vis['nA'])]+[m.body('b%d' % i).id for i in range(vis['nB'])]
    wn = ['U1','U2','U3','D1','D2','D3','CAM','SCREW']; jq = [m.jnt_qposadr[m.joint(n).id] for n in wn]; pq = [m.jnt_qposadr[m.joint('P%d' % i).id] for i in range(len(vis['wave']['px']))]
    sub = round(1/fps/m.opt.timestep); F = []; tq = []; t0 = time.time(); ev = []
    dead = np.zeros(nb, bool)
    for f in range(int(T*fps)):
        acc = np.zeros(m.nu); pk = np.zeros(m.nu)
        for _ in range(sub):
            mujoco.mj_step(m, d); acc += d.actuator_force; pk = np.maximum(pk, np.abs(d.actuator_force))
        x = d.xpos[bid].copy(); F.append((x, d.xquat[bid].copy(), d.qpos[jq].copy(), d.qpos[pq].copy(), np.linalg.norm(d.cvel[bid][:, 3:], axis=1))); tq.append((acc/sub, pk))
        new = (x[:, 2] < 0) & ~dead
        for i in np.where(new)[0]:
            j = max(0, f-6); ev.append((round(f/fps, 2), int(i), F[j][0][i].round(1).tolist())); dead[i] = True
            if not quiet: print('LOST', ev[-1], flush=True)
    out = dict(pos=np.array([a[0] for a in F]), quat=np.array([a[1] for a in F]), q=np.array([a[2] for a in F]), pist=np.array([a[3] for a in F]),
               speed=np.array([a[4] for a in F]), tq=np.array([a[0] for a in tq]), pk=np.array([a[1] for a in tq]), names=names, wn=wn, lost=ev, wall=time.time()-t0)
    return out, vis
if __name__ == '__main__':
    T = float(sys.argv[1]); o, v = run(T)
    np.savez_compressed('../out/run.npz', **{k: np.array(x) if k != 'lost' else np.array(len(x)) for k, x in o.items()}); json.dump(v, open('../out/vis.json', 'w'))
    print('wall %.1fs lost %d' % (o['wall'], len(o['lost'])))
    for i, n in enumerate(o['names']): print(n, 'mean torque N.mm %.3f  peak %.2f' % (o['tq'][60:, i].mean()/1e6*1, o['pk'][60:, i].max()/1e6))
    P = o['pos']
    for tag, r in (('A', range(v['nA'])), ('B', range(v['nA'], v['nA']+v['nB']))):
        print(tag, 'final z', np.sort(P[-1, list(r), 2]).round(0), 'max speed', o['speed'][:, list(r)].max().round(0))
