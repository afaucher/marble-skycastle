"""The hand-cranked screw rig exactly as printed: smooth, and cut into 0.2 mm layers."""
import sys,struct,subprocess,os; sys.path.insert(0,'../src'); import entry_rig as e; from entry_rig import *; from look import load; from multiprocessing import Pool
def layers(m,h=.2,z0=None):
    b=m.bounding_box(); z0=b[2] if z0 is None else z0; o=[]
    for i in range(int(np.ceil((b[5]-z0)/h-1e-6))):
        c=m.slice(float(z0+(i+.5)*h)); 
        if c.is_empty(): continue
        o.append(tri(M.extrude(c.simplify(.004),h).translate([0,0,float(z0+i*h)])))
    return np.concatenate(o)
def tri(m): g=m.to_mesh(); return np.asarray(g.vert_properties)[:,:3].astype(float)[np.asarray(g.tri_verts)]
def write(fn,body,scr,rpm=-20.):
    f=open(fn,'wb')
    for ty,p,T in((0,[],body),(1,[0,0,0,0,0,rpm*2*np.pi/60],scr)): f.write(struct.pack('<ii16d',ty,len(T),*(list(map(float,p))+[0]*16)[:16])+T.astype('<f8').tobytes())
def balls(fn,n=7): open(fn,'w').write(''.join('1 0 0 %.3f %.3f 0 0 0\n'%(-24-8.3*i,feed(-24-8.3*i)+4.25) for i in range(n)))
def go(a):
    nm,g,mu,crr,mass,T,tx,ty=a; subprocess.run(['./balls2',g,'rb.txt','rr_%s.bin'%nm,str(T),str(tx),str(ty),str(mu),str(crr),'.6','2e-5',str(mass)]); t,X,_=load('rr_%s.bin'%nm); n=X.shape[1]
    up=[int(np.sum(np.diff((X[:,i,2]>70).astype(int))==1)) for i in range(n)]; P=X[-1,:,:3]; w=X[-400:,:,:3]; st=np.ptp(w,axis=0).max(1)<.3
    return nm,sum(up),[P[i].round(1).tolist() for i in np.where(st)[0]],[P[i].round().tolist() for i in range(n) if X[-1,i,2]<20]
if __name__=='__main__':
    B=e.body(); S=e.screw(); write('rg_smooth.bin',tri(B),tri(S)); write('rg_layer.bin',layers(B),layers(S,.2,S.bounding_box()[2])); write('rg_back.bin',layers(B),layers(S,.2,S.bounding_box()[2]),20.); balls('rb.txt')
    ms,mp=2.104,.00124*4/3*np.pi*64*.9; J=[]
    for g in('smooth','layer'): J+=[('%s_steel'%g,'rg_%s.bin'%g,.25,.01,ms,24,0,0),('%s_steel_rough'%g,'rg_%s.bin'%g,.35,.02,ms,24,0,0),('%s_plastic'%g,'rg_%s.bin'%g,.35,.02,mp,24,0,0),('%s_plastic_rough'%g,'rg_%s.bin'%g,.45,.04,mp,24,0,0)]
    J+=[('wrongway','rg_back.bin',.25,.01,ms,24,0,0)]
    with Pool(4) as p:
        for r in p.imap(go,J): print(r[0],'| lifted in 24 s:',r[1],'| standing still:',r[2],'| fallen:',r[3],flush=True)
