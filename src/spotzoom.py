import sys; from whsec import *
def panel(ax,p,axis,w=13):
    cl=dict(castle='#cfc8b8',vaults='#b9c7a9',columns='#a9b9c7'); oth=['#d8b8a8','#e6d48f','#c7a9c9','#9fd0cf','#e0a0a0']; i=0
    for k,v in D.items():
        q=v^box(p[0]-w,p[0]+w,p[1]-w,p[1]+w,p[2]-w,p[2]+w)
        if q.is_empty(): continue
        s=q.translate([0,-p[1],0]).transform([[1,0,0,0],[0,0,1,0],[0,-1,0,0]]).slice(0.) if axis=='y' else q.translate([-p[0],0,0]).transform([[0,1,0,0],[0,0,1,0],[1,0,0,0]]).slice(0.)
        c=cl.get(k) or oth[i%5]; i+=k not in cl; vs=[];cs=[]
        for l in s.to_polygons(): l=np.asarray(l); vs+=l.tolist()+[l[0].tolist()]; cs+=[Path.MOVETO]+[Path.LINETO]*(len(l)-1)+[Path.CLOSEPOLY]
        if vs: ax.add_patch(PathPatch(Path(vs,cs),fc=c,ec='#333',lw=.6)); ax.plot([],[],c=c,lw=6,label=k)
    a=p[0] if axis=='y' else p[1]; ax.set_xlim(a-w,a+w); ax.set_ylim(p[2]-w,p[2]+w); ax.set_aspect('equal'); ax.legend(fontsize=7,loc='upper left'); ax.grid(alpha=.3)
if __name__=='__main__':
    R=[q for q in L if q[3]=='r']; f,a=plt.subplots(2,8,figsize=(34,9)); a=a.ravel()
    for i,(t,p,b,c) in enumerate(R[:8]):
        for j,x in enumerate('yx'):
            ax=a[2*i+j]; panel(ax,p,x); u,w=(p[0],b[0]) if x=='y' else (p[1],b[1]); ax.add_patch(plt.Rectangle((u-w/2,p[2]-.4),w,.8,color='red',alpha=.8)); ax.set_title('%s  %s=%.1f (%s across)'%(t,x,p[1] if x=='y' else p[0],'x' if x=='y' else 'y'))
    f.tight_layout(); f.savefig('../out/spotzoom.png',dpi=60)
