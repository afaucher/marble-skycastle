import json,sys
def groups(w):
    R=json.load(open('../out/ns_%s.json'%w))['R']; C=[]
    for r in sorted(R,key=lambda r:r['at'][2]):
        for c in C:
            if any(abs(r['at'][0]-q['at'][0])<5 and abs(r['at'][1]-q['at'][1])<5 and abs(r['at'][2]-q['at'][2])<4 for q in c): c.append(r); break
        else: C.append([r])
    o=[]
    for c in C:
        i=[r for r in c if r['kind'][0]=='s' and r['width']>=.7]; l=[r for r in c if r['kind']=='ledge' and r['reach']>=2.]; b=[r for r in c if r['kind']=='bridge' and r['reach']*2>=5]
        if i: o.append(('air',max(i,key=lambda r:r['width']),c))
        elif l: o.append(('ledge',max(l,key=lambda r:r['reach']),c))
        elif b: o.append(('bridge',max(b,key=lambda r:r['reach']),c))
    return len(C),o
if __name__=='__main__':
    for w in('back','middle','front','frameF','lidF','screw ringF'):
        n,o=groups(w); print('==',w,n)
        for k,r,c in sorted(o,key=lambda t:(t[0],-t[1]['reach'])): print(k,'reach',r['reach'],'width',r['width'],'at',r['at'],r['box'],'area',r['area'])
