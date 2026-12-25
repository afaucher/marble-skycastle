import split; from style import *; from stairarm import arm
d=split.load(('trees','tray','lid'),extra=True); f=d['forks']; R=add([m for n,m in d.items() if n not in('forks','cramps','dowels')])
for i in range(4):
    s=1 if i%2==0 else -1; m=arm(i>0,6.5); m=m if s>0 else m.mirror((1,0,0)); x=64. if s>0 else 100.; z=181.-31*i; o=[]
    for a in np.arange(0,30.1,.5):
        q=m.rotate([0,float(s*a),0]).translate([x,0,z]); u,v=(q^f).volume(),(q^R).volume(); o.append((a,u,v))
    fr=[a for a,u,v in o if u<.02 and v<.02]; print('arm',i+1,'free from',min(fr),'to',max(fr),'| below:',[(a,round(u,2),round(v,2)) for a,u,v in o if a<min(fr)][-2:],'| above:',[(a,round(u,2),round(v,2)) for a,u,v in o if a>max(fr)][:2])
