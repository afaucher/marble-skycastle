# The castle's back wall: follows the lowest roads in plan, stands on the lid, carries the roads and joins all the back piers. exec'd inside castle4.py
from scipy.ndimage import gaussian_filter1d as gf_
def seg_(k,f): c=T_[k]; return c[np.array([f(p) for p in c])]
a_=seg_('p1',lambda p:p[2]<56 and p[0]<-19 and p[1]>3); b_=seg_('ret',lambda p:p[1]>21 and -9<p[0]<25); c_=seg_('p2',lambda p:p[2]<52 and p[1]>3 and p[0]>50)
srt=lambda c:c if c[0,0]<c[-1,0] else c[::-1]
pw=np.concatenate([srt(a_),srt(b_),srt(c_)])[:,:2]; s_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(pw,axis=0),axis=1))]; k_=np.r_[True,np.diff(s_)>1e-6]; q_=np.arange(0,s_[-1],1.); pw=np.c_[[np.interp(q_,s_[k_],pw[k_,j]) for j in(0,1)]].T
pw=np.c_[[gf_(pw[:,j],3.,mode='nearest') for j in(0,1)]].T; s_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(pw,axis=0),axis=1))]; LW=s_[-1]
R3=np.concatenate([T_[k] for k in('p0','p1','p2','ret')]); top=[]
for p in pw:
    d=np.hypot(R3[:,0]-p[0],R3[:,1]-p[1]); n=d<8.5; top.append(R3[n,2].min()-5.3 if n.any() else np.nan)
top=np.array(top); over=~np.isnan(top); top=np.interp(np.arange(len(top)),np.where(over)[0],top[over]); free_=~over; top[free_]=np.minimum(top[free_],38.)
tw_=np.gradient(pw,axis=0); tw_/=np.linalg.norm(tw_,axis=1)[:,None]; nw_=np.c_[-tw_[:,1],tw_[:,0]]; print('back wall length %.0f'%LW,'height %.0f to %.0f'%(top.min(),top.max()),'free top at x',np.round(pw[free_][:,0]).astype(int).tolist()[::6])
def rib_(h,z0,z1,h1=None):      # wall slice of half thickness h (h1 at the top) between heights
    o=[]; h1=h if h1 is None else h1
    for i in range(0,len(pw)-1,2):
        j=min(i+2,len(pw)-1); P8=[]
        for k in(i,j):
            for sd in(-1,1): P8+=[(*(pw[k]+nw_[k]*h*sd),z0),(*(pw[k]+nw_[k]*h1*sd),float(z1[k]) if hasattr(z1,'__len__') else z1)]
        o.append(M.hull_points(np.array(P8)))
    return add(o)
HW=2.1; bw=rib_(HW,FL,top)+rib_(HW+1.9,FL,3.)+rib_(HW+1.9,2.99,5.,HW)      # wall, footing, sloped plinth
nb=int(round(LW/11.)); wn=[]; pcs=[np.array(p[:2]) for p in piers if p[6]=='deck']
for i in range(nb):
    j=int(np.argmin(abs(s_-(i+.5)*LW/nb))); o=pw[j]
    if min(np.hypot(*(o-c)) for c in pcs)<6.6 or i in(0,nb-1): continue
    t_=top[max(j-4,0):j+5].min(); zs=t_-9.5; 
    if zs<16: continue
    u,v=tw_[j],nw_[j]; wn.append((M.extrude(rarch(2.5,zs,11.),16).rotate([90,0,0]).translate([0,8,0])).transform([[u[0],v[0],0,o[0]],[u[1],v[1],0,o[1]],[0,0,1,0]]))
bw-=add(wn); print('windows',len(wn))
# four low buttresses take the steel pins into the lid
WP=[]
ws=[float(np.array(w.bounding_box())[[0,3]].mean()) for w in wn]
for x_ in(-88,-32,32,92):
    c_=[j for j in range(6,len(pw)-6) if abs(pw[j][0]-x_)<12]; j=max(c_,key=lambda j:min([abs(pw[j][0]-w) for w in ws]+[9.])-.12*abs(pw[j][0]-x_)); o=pw[j]; an=float(np.arctan2(tw_[j][1],tw_[j][0])); WP.append([float(o[0]),float(o[1])]); bw+=prism(o,an,4.2,4.0,FL,7.5)+M.hull_points(np.r_[lay(rpts(o,an,4.2,4.0),7.4),lay(rpts(o,an,2.6,2.0),11.5)])
bw=bw-add([sweep(c,4.85) for c in T_.values()]); json.dump(WP,open('../out/wallpins.json','w')); print('wall pins',np.round(WP,1).tolist())
bw=clear('back wall',bw-add([sweep(c,4.85) for c in T_.values()]),50)-pins; put('back wall','stone',bw)
