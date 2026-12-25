exec(open('shots.py').read().split("ol=mk(")[0])
import split
def prints(path,skip=('trees','tray','lid','screw ring','cramps','dowels','forks')):
    D=load(path); return add([mk(v) for k,v in D.items() if k not in skip])
Ao=prints('/home/user/marble/style/castle.json',('trees','tray','lid','screw ring','cramps','dowels','forks','rock')); An=prints('../style/castle.json'); S=[]
def face(m,ys):      # colour what lies on a cut plane
    v,f=m2(m); a=v[f]; c=np.zeros(len(f),'u1')
    for y in ys: c[(abs(a[:,:,1]-y)<.02).all(1)]=3
    return v,f,c
for t,A in(('Before',Ao),('Now',An)):
    S.append(scene(t+': back part, seen from the cut','',[face(split.cut(A,'back'),(0.,))],(-.18,-1,.12)))
for t,A in(('Before',Ao),('Now',An)):
    S.append(scene(t+': the columns under the tipping tower','',[face(split.cut(A,'back')^box(36,130,-1,45,-1,70),(0.,))],(-.3,-1,.15)))
K='[[.8,.78,.74],[.94,.6,.1],[.88,.1,.1],[.25,.5,.85],[.62,.6,.57],[.55,.57,.6]]'
t=open('needsup_page.html').read(); i=t.index('<h1>'); j=t.index('<div id=g>'); t=t[:i]+'<h1>Where the cut goes through</h1><p>Blue: the flat faces left by the cut.</p>'+t[j:]; i=t.index('K=[['); j=t.index(']];',i)+2; t=t[:i]+'K='+K+t[j:]; open('../out/shot_cut.html','w').write(t.replace('__D__',json.dumps(S)))
