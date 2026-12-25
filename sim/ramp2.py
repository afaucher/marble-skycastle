from ramp1 import *; import ramp1
def side(m): r=m.rotate([0,90,0]); q=layers(r); q=np.stack([-q[:,:,2],q[:,:,1],q[:,:,0]],-1); return q      # layers of a part printed on its side, turned back
if __name__=='__main__':
    B=e.body(); S=e.screw(); Z=e.cap_(); b=layers(B); b=b[(abs(b[:,:,0]).min(1)<9)&(b[:,:,1].min(1)<-9)&(b[:,:,2].max(1)>26)]; s=layers(S,.2,S.bounding_box()[2])
    V=dict(R15=dict(),R12=dict(s1=.21,s2=.12),R19=dict(s1=.34,s2=.16))
    for n,k in V.items():
        A=e.ramp(**k); print(n,[m.status().name for m in A],'pieces',[len(m.decompose()) for m in A],'overlap body',[round((m^B).volume(),2) for m in A],'gap to screw %.2f'%min(A[0].min_gap(S.rotate([0,0,a]),4) for a in range(0,360,30)))
        path=[(0,y,float(rampc(y,**k))) for y in np.linspace(-84,-15.2,60)]; v=[((M.sphere(3.97,48).translate(list(p)))^B).volume() for p in path]; print('   ball against body on the way: %.2f mm3 at'%max(v),np.round(path[int(np.argmax(v))],1),'highest ball centre',round(path[0][2],1))
        write('rg_%s.bin'%n,np.concatenate([b]+[side(m) for m in A]),s)
    table([(n,.35,c,y,float(rampc(y,**V[n]))+.2,10) for n in V for c in(.02,.055,.09,.13) for y in(-22,-44,-75)],10)
