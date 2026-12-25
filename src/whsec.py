import sys; from style import *; import split
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; from matplotlib.path import Path; from matplotlib.patches import PathPatch
from needmap import classify
L=[];n=0
for w in('back','middle','front'):
    red,blue=classify(w); red.sort(key=lambda t:-t[0]['at'][2])
    for r,c in red: n+=1; L.append((n,r['at'],r['box'],'r'))
    for r,c in blue: L.append(('b',r['at'],r['box'],'b'))
D=split.load(); A=add(list(D.values())); C={}
def sec(m,y): return m.translate([0,-y,0]).transform([[1,0,0,0],[0,0,1,0],[0,-1,0,0]]).slice(0.)
def draw(ax,m,y,xr,zr,cols=None):
    for k,v in D.items():
        q=sec(v^box(xr[0]-5,xr[1]+5,y-1,y+1,zr[0]-5,zr[1]+5),y); vs=[];cs=[]
        for p in q.to_polygons(): p=np.asarray(p); vs+=p.tolist()+[p[0].tolist()]; cs+=[Path.MOVETO]+[Path.LINETO]*(len(p)-1)+[Path.CLOSEPOLY]
        if vs: ax.add_patch(PathPatch(Path(vs,cs),fc={'castle':'#cfc8b8','vaults':'#b9c7a9','columns':'#a9b9c7'}.get(k,'#d8b8a8'),ec='#555',lw=.4))
    ax.set_xlim(*xr); ax.set_ylim(*zr); ax.set_aspect('equal'); ax.set_title('y=%g'%y)
if __name__=='__main__':
    ys=[18.5,15,11.5,8.5,-3.2,-4.6,-5.8,-8.2]; f,a=plt.subplots(2,4,figsize=(26,30))
    for ax,y in zip(a.flat,ys):
        draw(ax,A,y,(-116,-26),(0,215))
        for t,p,b,c in L:
            if abs(p[1]-y)<b[1]/2+.8 and -116<p[0]<-26: ax.add_patch(plt.Rectangle((p[0]-b[0]/2,p[2]-.8),b[0],1.6,color={'r':'red','b':'blue'}[c])); ax.text(p[0]+b[0]/2+1,p[2]-3,str(t),color=c,fontsize=15,weight='bold')
    f.tight_layout(); f.savefig('../out/whsec.png',dpi=62)
