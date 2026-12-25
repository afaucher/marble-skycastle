import json,base64,numpy as np
from spots import groups
def classify(w):
    red=[];blue=[]
    for k,r,c in groups(w)[1]:
        cant=r['kind']=='bridge' and r['reach']>max(r['box'])/2+1.6
        if k=='air' or ((k=='ledge' or cant) and r['reach']>=2.95 and r['area']>=1.5 and r['at'][2]>1): red.append((r,c))
        elif k=='bridge': blue.append((r,c))
    return red,blue
if __name__=="__main__":
    T=[];n=0
    for w,views in(('back',((( -.35,-1,-.4),'back part, seen from the cut'),((.4,1,-.4),'back part, seen from outside'))),('middle',(((-.35,-1,-.4),'middle part, seen from the front cut'),((.4,1,-.4),'middle part, seen from the back cut'))),('front',(((.3,1,-.35),'front part, seen from the cut'),))):
        d=json.load(open('../out/ns_%s.json'%w)); V=np.frombuffer(base64.b64decode(d['v']),'<f4').reshape(-1,3); F=np.frombuffer(base64.b64decode(d['f']),'<u4').reshape(-1,3)
        a=V[F]; q=np.cross(a[:,1]-a[:,0],a[:,2]-a[:,0]); q/=np.linalg.norm(q,axis=1)[:,None]+1e-12; ang=np.degrees(np.arcsin(np.clip(-q[:,2],-1,1))); ce=a.mean(1); col=np.where((ang>64.5)&(ang<=70.5)&(ce[:,2]>.5),1,0)
        red,blue=classify(w); red.sort(key=lambda t:-t[0]['at'][2]); M=[]
        for S,cc in((blue,3),(red,2)):
            for r,c in S:
                for g in c:
                    p,b=g['at'],g['box']; k=(ang>35)&(abs(ce[:,0]-p[0])<b[0]/2+1.2)&(abs(ce[:,1]-p[1])<b[1]/2+1.2)&(abs(ce[:,2]-p[2])<1.3); col[k]=cc
        for r,c in red: n+=1; M.append(dict(n=n,p=r['at'])); print(n,w,r['kind'],'reach',r['reach'],'at',r['at'],r['box'],r['area'])
        print(w,'red',len(red),'blue',len(blue),'widest bridge span',max([2*r['reach'] for r,c in blue]+[0]))
        for dr,t in views: T.append(dict(title=t[0].upper()+t[1:],dir=dr,box=d['box'],marks=M,v=d['v'],f=d['f'],col=base64.b64encode(col.astype('u1').tobytes()).decode(),wide=w=='front'))
    h=open('needmap.html').read().replace('__D__',json.dumps(T)); open('../out/needmap_out.html','w').write(h)
