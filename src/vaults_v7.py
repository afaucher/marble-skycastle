# smooth vaults under every marble run. exec'd inside castle4.py (uses its names).
# Each support carries a smooth flared trumpet; the underside never lies flatter than MA from vertical on the way to its support.
sm=lambda deg:1/np.tan(np.radians(deg)); RO_={}; 
for k in('p0','p1','p2','ret'):
    w=T_[k]; sl=np.r_[0,np.cumsum(np.linalg.norm(np.diff(w[:,:2],axis=0),axis=1))]; tn=np.gradient(w[:,:2],axis=0); tn/=np.linalg.norm(tn,axis=1)[:,None]; RO_[k]=(w,sl,tn)
W_=lambda k,q:np.array([np.interp(q,RO_[k][1],RO_[k][0][:,j]) for j in range(3)])
def Nn(k,q): _,sl,tn=RO_[k]; j=min(np.searchsorted(sl,q),len(sl)-1); return np.array([-tn[j,1],tn[j,0],0.])
ALL=np.concatenate([np.c_[RO_[k][0],np.full(len(RO_[k][0]),i),RO_[k][1]] for i,k in enumerate(RO_)])
KE=-5.8                                   # keel of the trough below the ball centre
stone_=keep+tw+stair+wheel; EVs=mech+gears; print('  solids ready',stone_.num_tri(),EVs.num_tri(),'%.0fs'%(time.time()-t0),flush=True)
def hit(L_,solid):      # share of each little cylinder (x,y,r,z0,z1) that lies inside a big solid; done in a few batches
    out=np.zeros(len(L_)); used=[]
    for i,c in enumerate(L_):
        for b in used:
            if all(np.hypot(c[0]-L_[j][0],c[1]-L_[j][1])>c[2]+L_[j][2]+.1 or c[3]>L_[j][4]+.1 or c[4]<L_[j][3]-.1 for j in b): b.append(i); break
        else: used.append([i])
    for b in used:
        x=add([cyl_(L_[i][:2],L_[i][2],L_[i][3],L_[i][4],8) for i in b])^solid
        for q in x.decompose():
            bb=q.bounding_box(); c=((bb[0]+bb[3])/2,(bb[1]+bb[4])/2,(bb[2]+bb[5])/2); j=min(b,key=lambda i:np.hypot(L_[i][0]-c[0],L_[i][1]-c[1])+max(0,L_[i][3]-c[2],c[2]-L_[i][4])); out[j]+=q.volume()/(np.pi*L_[j][2]**2*(L_[j][4]-L_[j][3])*.9)
    return out
rad=lambda h:1.05+min(h,150)/100
cyl_=lambda c,r,z0,z1,n=20:M.cylinder(float(z1-z0),r,r,n).translate([float(c[0]),float(c[1]),float(z0)])
def below(x,y,z,r=9.):      # roads passing under a point, highest first: (level, sideways distance)
    d=np.hypot(ALL[:,0]-x,ALL[:,1]-y); I=np.where((d<r)&(ALL[:,2]<z-9))[0]; out=[]
    for j in I[np.argsort(-ALL[I,2])]:
        for o in out:
            if abs(o[0]-ALL[j,2])<5:
                if d[j]<o[1]: o[1]=d[j]; o[0]=ALL[j,2]
                break
        else: out.append([ALL[j,2],d[j]])
    return out
def drop(x,y,z,lat=5.55):      # where a pier from here comes down: ('rail',z) or ('deck',0), None if it would stand in a road
    for zt,d in below(x,y,z):
        if d<5.2: return None
        if d<=6.5 and lat>1: return('rail',zt+1.5) if z-zt>13 else None
        if d<5.1+rad(z): return None
    return('deck',FL)
free=lambda x,y,z:min([z+KE-(zt+4.9) for zt,d in below(x,y,z,8.)] or [40.])       # height between this road's keel and the balls under it
GR=dict(rail=13.2,deck=22.); M60=sm(60); ED=2.2
def chain(cand,target,mx,q0,q1,brk=500.):      # evenly spaced choice among the places where a pier can stand; cand = [(q,extra cost,data)]
    cand=sorted(cand,key=lambda c:c[0]); n=len(cand)
    if not n: return []
    q=np.array([c[0] for c in cand]); e=np.array([c[1] for c in cand]); best=np.full(n,1e9); prev=np.full(n,-1)
    for i in range(n):
        best[i]=(max(0,q[i]-q0-target/2))**2*3+e[i]
        if i:
            g=q[i]-q[:i]; c=best[:i]+np.where(g<=mx,(g-target)**2,brk+3*np.maximum(g-target,0)**2)+np.where(g<target*.62,1e4,0)+e[i]; j=int(c.argmin())
            if c[j]<best[i]: best[i]=c[j]; prev[i]=j
    end=best+np.maximum(0,q1-q-target/2)**2*3; i=int(end.argmin()); out=[]
    while i>=0: out.append(cand[i]); i=prev[i]
    return out[::-1]
fans=[]; co=[]; va=[]; piers=[]; PR=[]
for k in RO_:
    w,sl,_=RO_[k]; L=sl[-1]-(13. if k in('p2','ret') else 0); q0={'p0':28.,'p1':15.}.get(k,1.); pc=[]; meta=[]
    for q in np.arange(q0+1,L-1,1.):      # both rails of the road straight below
        p,n=W_(k,q),Nn(k,q); xy=[p[:2]+n[:2]*5.55*sd for sd in(-1,1)]; t=[drop(*a,p[2]) for a in xy]
        if all(a and a[0]=='rail' for a in t) and abs(t[0][1]-t[1][1])<3: meta.append((q,xy,t,p)); pc+=[(*a,1.05,b[1],p[2]-5) for a,b in zip(xy,t)]
    f=hit(pc[::1],EVs) if pc else []; good=[(m[0],0.,m) for i,m in enumerate(meta) if max(f[2*i]*(pc[2*i][4]-pc[2*i][3]),f[2*i+1]*(pc[2*i+1][4]-pc[2*i+1][3]))<.12]
    pr=chain(good,GR['rail'],17.5,q0,L) if len(good)>14 else []; cq=np.array([c[0] for c in pr])
    hs_=np.array([c[2][3][2]-np.mean([t[1] for t in c[2][2]])+1.5 for c in pr])
    for i,(q,_,(qq,xy,t,p)) in enumerate(pr):
        near=np.abs(cq-q)<30; h=hs_[near].mean(); c=float(np.clip((hs_[near].min()-13.6)/.97,.3,3.6)); gl=q-cq[i-1] if i and q-cq[i-1]<=17.5 else None; gr=cq[i+1]-q if i+1<len(pr) and cq[i+1]-q<=17.5 else None
        for a,b in zip(xy,t): fans.append((k,q,a,1.05,c,np.hypot(5.55,6.6)-1.05,gl,gr,b[1]+1.5)); va+=[cyl_(a,1.05,b[1],p[2]-4),cyl_(a,1.5,b[1]+.8,b[1]+1.9)]
    # stretches with no road below: single piers under the middle, or stone that is already there
    need=[q for q in np.arange(q0+1,L-1,1.) if not len(cq) or np.abs(cq-q).min()>9]; seg=[]
    for q in need:
        if seg and q-seg[-1][1]<1.5: seg[-1][1]=q
        else: seg.append([q,q])
    nd=0; nw=0
    for a0,a1 in seg:
        if a1-a0<4: continue
        cs_=[]; cw=[]
        for q in np.arange(a0,a1+.1,1.5):
            p,n=W_(k,q),Nn(k,q)
            for sd,lat in((1,0),(1,5.6),(-1,5.6),(1,7.5),(-1,7.5)):
                xy=p[:2]+n[:2]*lat*sd; cw.append((*xy,1.,p[2]-13,p[2]-6.5,q,lat))
                if lat>6 or not(BX[0]+4<xy[0]<BX[1]-4 and BX[2]+4<xy[1]<BX[3]-4): continue
                a=drop(*xy,p[2],lat)
                if a and p[2]-9-a[1]>1: cs_.append((*xy,1.05 if a[0]=='rail' else rad(p[2]),max(a[1],FL+.5),p[2]-6.5,q,lat,a))
        fw=hit([c[:5] for c in cw],stone_); fs_=hit([(c[0],c[1],c[2]+.6,c[3],c[4]) for c in cs_],EVs)
        cd=[(c[5],c[6]*2.,('wall',c[:2],1.,None)) for c,f in zip(cw,fw) if f>.8]+[(c[5],8+c[6]*6+(c[4]-c[3])/6,('pier',c[:2],c[2],c[7])) for c,f in zip(cs_,fs_) if f*(c[4]-c[3])<.02]
        ch=chain(cd,min(GR['deck'],max(8,(a1-a0)*.9)),28.,a0,a1); q_=[c[0] for c in ch]
        if not ch: continue
        G_=[b-a for a,b in zip(q_,q_[1:]) if b-a<=28]; R=max(G_+[14.])/2
        for i,(q,_,(kind,xy,r,a)) in enumerate(ch):
            p=W_(k,q); lat=np.hypot(xy[0]-p[0],xy[1]-p[1]); gl=q-q_[i-1] if i and q-q_[i-1]<=28 else None; gr=q_[i+1]-q if i+1<len(ch) and q_[i+1]-q<=28 else None
            fans.append((k,q,xy,r,3.2,np.hypot(R,5.6 if lat>1 else 0)-r,gl,gr,-99)); nw+=kind=='wall'; nd+=kind!='wall'
            if kind=='pier': piers.append((*xy,a[1],p[2],k,r,a[0]))
    print('  road',k,'pairs',len(pr),'single piers',nd,'on walls',nw,flush=True)
for x,y,zb,zt,k,r,kd in sorted(piers,key=lambda p:-p[3]):
    if kd=='deck' and rocktop(x,y)>0 and all(np.hypot(x-a,y-b)>21 for a,b,_ in PR): PR.append((x,y,min(rocktop(x,y),zt-18)))
for x,y,zb,zt,k,r,kd in piers:
    if kd=='rail': va+=[cyl_((x,y),1.05,zb,zt-4.),cyl_((x,y),1.5,zb+.8,zb+1.9)]; continue
    z0=max([c for a,b,c in PR if np.hypot(x-a,y-b)<8]+[FL]); co+=[cyl_((x,y),r,max(z0-5,FL),zt-5.5,24),box(x-r-1.3,x+r+1.3,y-r-1.3,y+r+1.3,max(z0-5,FL),z0+3),cyl_((x,y),r+.8,z0+2.9,z0+4.2,24)]
def band(k,qa,qb,w_,h0,h1):
    L=RO_[k][1][-1]; qs=np.linspace(max(qa,0),min(qb,L),max(3,int((qb-qa)/3.))); return add([M.hull_points(np.array([(W_(k,q)+Nn(k,q)*w_*sd+[0,0,h]) for q in(a,b) for sd in(-1,1) for h in(h0,h1)])) for a,b in zip(qs,qs[1:]) if b-a>.05])
ceil_={}
for k,q,xy,r,c,R,gl,gr,lo in fans:
    p=W_(k,q); P_=lambda t:M60*t+c*(1-np.exp(-t/ED)); zs=p[2]+KE-P_(R); zs=max(zs,lo); t=np.linspace(0,1,13)**1.35*(R+9); top=zs+P_(t[-1])+.1
    m=M.revolve(CS([[(0,zs-1.2),(r*.98,zs-1.2)]+[(r+a,zs+P_(a)) for a in t]+[(r+t[-1],top),(0,top)]]),40)
    e=2.; g=(W_(k,min(q+e,RO_[k][1][-1]))-W_(k,max(q-e,0))); u=g[:2]/np.hypot(*g[:2]); s_=g[2]/np.hypot(*g[:2]); dz=-s_*float(np.dot(np.array(xy)-p[:2],u))
    m=m.transform([[1,0,0,float(xy[0])],[0,1,0,float(xy[1])],[s_*u[0],s_*u[1],1,-dz]])      # tilts with the road, so both sides of an arch meet at the same height
    z_=band(k,q-(gl/2+2 if gl else R+3),q+(gr/2+2 if gr else R+3),6.35,-45,-1.6); lat=np.hypot(xy[0]-p[0],xy[1]-p[1])
    if lat>6: a_=float(np.degrees(np.arctan2(p[1]-xy[1],p[0]-xy[0]))); z_+=box(-r,lat,-1.9,1.9,p[2]-40,p[2]-1.8).rotate([0,0,a_]).translate([float(xy[0]),float(xy[1]),0])
    va.append(m^z_)
    ceil_.setdefault(k,[]).append((q,(gl/2 if gl else R),(gr/2 if gr else R),R,lat,r))
for k in RO_:
    Q=np.arange(28. if k=='p0' else 1,RO_[k][1][-1]-1,1.); c_=ceil_.get(k,[]); flat=np.array([min([np.hypot(q-f[0],f[4])-f[5]-f[3] for f in c_ if abs(q-f[0])<20]+[99.]) for q in Q]); bad=flat>.6; run_=[]
    for q,b,f in zip(Q,bad,flat):
        if b and run_ and q-run_[-1][1]<1.5: run_[-1][1]=q
        elif b: run_.append([q,q])
    print('  road',k,'on 60 degree vaults %.0f%%'%(100*(~bad).mean()),'flat stretches (mm long, where)',[(int(b-a+1),W_(k,(a+b)/2).round().astype(int).tolist()) for a,b in run_])
vs=add([sweep(c,4.85) for c in T_.values()]); vault=clear('vaults',add(va)-vs,8)-pins; print('vault pieces',len(vault.decompose()))
cols=clear('columns',add(co)-vs,8); put('columns','stone',cols); put('vaults','stone',vault,.3)
