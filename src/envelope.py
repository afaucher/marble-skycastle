"""Swept clearance solids of every REAL moving part (from the viewer's own meshes and motion), grown by a gap. Saved per group."""
import json, numpy as np, pickle
from style import *
GAP=1.0
D=json.load(open('../out/scene.json')); C=np.array([[1,0,0],[0,0,-1],[0,1,0.]]); off=np.array([[0,0,0],[1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1]])*GAP
def group(o,W0):
    k=o['k']; c=(W0.min(0)+W0.max(0))/2
    if k in('ba','bb') and len(o['p'])//3>300 : return 'balls'
    if k=='arm' or k=='ba': return 'arms'
    if k=='piston': return 'pistons'
    if k=='teal': return 'screw' if abs(c[0])<5 and abs(c[1])<5 else 'lift wheels'
    if k=='power': return 'camshaft' if abs(c[1]+57)<8 else 'lift gears' if c[0]<-36 and c[2]>10 and abs(c[1])<20 else 'base gears'
    return k
def load():
    G=[]
    for i,o in enumerate(D):
        v=np.array(o['p']).reshape(-1,3); m=np.array(o['m']).reshape(-1,4,4).transpose(0,2,1); R=np.einsum('ij,njk->nik',C,m[:,:3,:3]); t=m[:,:3,3]@C.T; G.append(dict(o=o,v=v,R=R,t=t,mov=len(m)>1,W0=v@R[0].T+t[0]))
    return G
def envelopes():
    E={}; n=0
    for g in load():
        o=g['o']; k=o['k']
        if not g['mov'] and k!='power': continue
        grp=group(o,g['W0'])
        if k in('ba','bb') and np.ptp(g['t'],axis=0).max()>14: continue      # rolling balls handled as paths
        v=np.unique(g['v'].round(2),axis=0)
        if k in('power','teal'):                                             # turns about an axis: use a cylinder envelope in slices along it
            W=np.concatenate([v@g['R'][j].T+g['t'][j] for j in range(0,len(g['R']),12)])
            c0=np.array([0,0,0.]); 
            if grp=='camshaft': ax=np.array([np.cos(np.radians(22)),0,np.sin(np.radians(22))]); p0=np.array([-78,-57,11.2])
            elif grp=='screw': ax=np.array([0,0,1.]); p0=np.zeros(3)
            else:
                if g['mov']: dR=g['R'][1]@g['R'][0].T; w=np.array([dR[2,1]-dR[1,2],dR[0,2]-dR[2,0],dR[1,0]-dR[0,1]]); ax=np.eye(3)[np.argmax(abs(w))]; p0=np.linalg.pinv(np.eye(3)-dR)@(g['t'][1]-dR@g['t'][0])
                else: s=np.ptp(g['W0'],axis=0); ax=np.eye(3)[np.argmax(s)]; p0=(g['W0'].min(0)+g['W0'].max(0))/2      # plain shafts
            h=(W-p0)@ax; r=np.linalg.norm(W-p0-h[:,None]*ax,axis=1); a,b=h.min(),h.max(); parts=[(a,b,r.max())]
            th=np.degrees(np.arccos(ax[2])); ph=np.degrees(np.arctan2(ax[1],ax[0]))
            for a,b,q in parts: E.setdefault(grp,[]).append(cyl(q+GAP,a-GAP,b+GAP,n=64).rotate([0,float(th),float(ph)]).translate(p0.tolist()))
        else:
            seen=set()
            for j in range(len(g['R'])):
                key=tuple(np.r_[g['R'][j].ravel()*60,g['t'][j]*4].round().astype(int))
                if key in seen: continue
                seen.add(key); W=v@g['R'][j].T+g['t'][j]
                if len(W)>60: W=W[np.unique(np.concatenate([np.argsort(W@d)[-3:] for d in np.random.default_rng(1).normal(size=(40,3))]))]
                E.setdefault(grp,[]).append(M.hull_points((W[:,None]+off[None]*(1.7 if grp in('arms','balls','pistons') else 1)).reshape(-1,3).astype('f4')))
    return {k:add(v) for k,v in E.items()}
if __name__=='__main__':
    E=envelopes(); st={}
    for k,m in E.items(): b=m.bounding_box(); print(k,'tris',m.num_tri(),'box',np.round(b,0).tolist()); g=m.to_mesh64(); st[k]=(np.array(g.vert_properties),np.array(g.tri_verts))
    G=load(); from collections import Counter
    print(Counter((g['o']['k'],g['mov']) for g in G)); S=[]
    for g in G:
        if not g['mov'] and g['o']['k'] in('motor','case','elec','bearing'): S.append((g['W0'].min(0),g['W0'].max(0)))
    st['_static']=S; pickle.dump(st,open('../out/env.pkl','wb'))
