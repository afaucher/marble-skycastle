"""Give a test print its next version number: python release.py name "what changed" [name "what changed" ...]
The rig scripts write testpiece/<name>.stl. This copies it to prints/<name>_v<N>.stl, removes the older copy (git keeps it) and rewrites prints/VERSIONS.md.
A file whose content has not changed keeps its number."""
import sys,json,hashlib,os,shutil,glob
R=os.path.dirname(os.path.abspath(__file__))+'/..'; J=R+'/prints/versions.json'
def load(): return json.load(open(J)) if os.path.exists(J) else {}
RIG={'screw':'screw','cam':'cam','wheel':'wheel','drive':'drive','tip':'tip'}
_ok={}
def gate(name):      # no version number without passing check_rigs.py (and its self-test)
    k=name.split('_')[0]
    if k not in RIG: print(name,': not a mechanism, no assembly check'); return True
    if k not in _ok: import check_rigs; _ok[k]=check_rigs.check(k) and check_rigs.selftest()
    if _ok[k] and name.endswith('_fix'):      # a plate with only some of the parts: each piece must be one the check has seen
        import check_rigs; q=check_rigs.RIGS[k](); q=check_rigs.unknown(q['parts'],name); [print('       FAIL:',x) for x in q]; return not q
    return _ok[k]
def release(name,note,test='',n=None):
    if not gate(name): sys.exit(name+' NOT released: it fails the assembly check above')
    V=load(); src=f'{R}/testpiece/{name}.stl'; h=hashlib.sha1(open(src,'rb').read()).hexdigest(); v=V.get(name)
    if v and v['sha1']==h: print(name,'unchanged, still v%d'%v['v']); return
    n=n or (v['v']+1 if v else 1); log=(v or {}).get('log',[])+[[n,note]]
    for f in glob.glob(f'{R}/prints/{name}_v[0-9]*.stl'): os.remove(f)
    shutil.copy(src,f'{R}/prints/{name}_v{n}.stl'); V[name]=dict(v=n,sha1=h,test=test or (v or {}).get('test',''),log=log); json.dump(V,open(J,'w'),indent=1); table(V); print(name,'-> v%d'%n)
def table(V):
    o=['# Current test prints','','Print the file listed here. A higher number in the same name replaces every lower one.','','| Test | File | What changed in this version |','|---|---|---|']
    for k,v in sorted(V.items(),key=lambda x:(x[1]['test'],x[0])): o.append(f"| {v['test']} | `{k}_v{v['v']}.stl` | {v['log'][-1][1]} |")
    o+=['','## History','']+[f"- `{k}` v{n}: {t}" for k,v in sorted(V.items(),key=lambda x:(x[1]['test'],x[0])) for n,t in v['log']]
    open(R+'/prints/VERSIONS.md','w').write('\n'.join(o)+'\n')
if __name__=='__main__':
    for a,b in zip(sys.argv[1::2],sys.argv[2::2]): release(a,b)
