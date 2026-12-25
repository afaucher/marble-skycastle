exec(open('shots.py').read().split("ol=mk(")[0])
C=mk(N['corbels']); q=sorted(C.decompose(),key=lambda m:-m.volume()); print(len(q),'pieces',[ (round(m.volume()),[round(v) for v in m.bounding_box()]) for m in q[:34]])
al=[(v,f,2 if k=='corbels' else 0) for k,(v,f) in N.items() if k not in('trees','tray','lid','screw ring','cramps','dowels')]
def crop2(b):
    r=[]
    for k,vf in N.items():
        if k in('trees','tray','lid','screw ring','cramps','dowels'): continue
        m=mk(vf)^box(*b)
        if not m.is_empty(): r.append((*m2(m),2 if k=='corbels' else 0))
    return r
S=[scene('Back','',al,(-.45,1,-.35)),scene('Front','',al,(-.35,-1,-.45)),scene('Wheels, back','',crop2((-128,-20,-2,45,30,205)),(-.4,1,-.6)),scene('Keep, back','',crop2((-35,40,-2,45,30,200)),(.3,1,-.6)),scene('Tipping tower, back','',crop2((38,130,-2,45,30,225)),(.5,1,-.6)),scene('Wheels, front','',crop2((-128,-20,-60,2,30,205)),(-.4,-1,-.6)),scene('Keep, front','',crop2((-35,40,-60,2,20,200)),(.3,-1,-.6)),scene('Tower, front','',crop2((38,130,-50,2,20,225)),(.5,-1,-.6))]
K='[[.8,.78,.74],[.94,.6,.1],[.88,.1,.1],[.45,.6,.85],[.62,.6,.57],[.55,.57,.6]]'
t=open('needsup_page.html').read(); i=t.index('<h1>'); j=t.index('<div id=g>'); t=t[:i]+'<h1>What the automatic step added (red)</h1>'+t[j:]; i=t.index('K=[['); j=t.index(']];',i)+2; t=t[:i]+'K='+K+t[j:]; open('../out/shot_corb.html','w').write(t.replace('__D__',json.dumps(S)))
