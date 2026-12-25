import json,collections,sys
for w in('back','middle','front'):
    R=json.load(open('../out/ns_%s.json'%w))['R']; C=[]
    for r in sorted(R,key=lambda r:r['at'][2]):
        for c in C:
            if any(abs(r['at'][0]-q['at'][0])<5 and abs(r['at'][1]-q['at'][1])<5 and abs(r['at'][2]-q['at'][2])<4 for q in c): c.append(r); break
        else: C.append([r])
    print('==',w,len(C),'groups; shown: ledges over 1.8, starts over .7, bridges over 4.5')
    for c in C:
        k=collections.Counter(q['kind'][:6] for q in c); L=dict(ledge=1.8,starts=.7,bridge=4.5); b=max(c,key=lambda q:q['width']/L[q['kind'][:6]])
        if b['width']>=L[b['kind'][:6]]: print(b['kind'][:6],'width %.1f'%b['width'],'at',b['at'],b['box'],'group area %.0f'%sum(q['area'] for q in c))
