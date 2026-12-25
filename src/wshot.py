exec(open('shots.py').read().split("ol=mk(")[0]); NM=load('../style/castle_nomount.json')
al=lambda D:[(v,f,3 if k=='back wall' and HI else 5 if k in('tray','lid') else 0) for k,(v,f) in D.items() if k not in SK]
HI=0; S=[scene('Without the mountain: loose piers','',al(NM),(-.45,1,.35)),scene('Piers built into a wall','',al(N),(-.45,1,.35)),scene('From the back right','',al(N),(.6,1,.4)),scene('From below: what stands on the bed','',[x for x in al(N) if x[2]!=5],(-.2,.6,-1))]
K='[[.8,.78,.74],[.94,.6,.1],[.88,.1,.1],[.45,.6,.85],[.62,.6,.57],[.55,.57,.6]]'
t=open('needsup_page.html').read(); i=t.index('<h1>'); j=t.index('<div id=g>'); t=t[:i]+'<h1>Back wall</h1>'+t[j:]; i=t.index('K=[['); j=t.index(']];',i)+2; t=t[:i]+'K='+K+t[j:]; open('../out/shot_wall.html','w').write(t.replace('__D__',json.dumps(S)))
