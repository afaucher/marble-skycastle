from rig import *; from layers import layers; import slope_plate as sp
def sim(a):
    c,ma,tx,ty,geo=a; f='sl_%g_%g_%g_%g_%s'%(c,ma,tx,ty,geo); T=9
    L=[];K=[]
    for d,g,y in sp.rows():
        z=sp.cz(d)
        for s0 in(4,36,58,76): i=int(np.searchsorted(sp.S_,s0)); L.append('1 %.2f %.3f %.3f %.3f 0 0 0'%({4:3.6,36:2.4,58:1.2,76:.05}[s0]*1.,sp.XY[i,0],sp.XY[i,1]+y,z[i]+.12)); K.append((d,g,y,s0))
    # one ball at a time per lane: start the lowest one first; each has a lane copy to itself, so only the start time differs
    open(f+'.txt','w').write('\n'.join(L)); subprocess.run(['./balls2',geo,f+'.txt',f+'.bin',str(T),str(tx),str(ty),'.35',str(c),'.5','3e-5',str(ma)]); t,X,_=load(f+'.bin'); os.remove(f+'.bin'); os.remove(f+'.txt')
    R={}
    for i,(d,g,y,s0) in enumerate(K): R.setdefault((g,d),[]).append(bool(X[-1,i,0]>sp.XY[-1,0]-24-0))
    return a,R
if __name__=='__main__':
    m=M.batch_boolean([sp.lane(d,g).translate([0,y,0]) for d,g,y in sp.rows()],OP)
    for n,q in(('slope_L.bin',layers(m)),('slope_12.bin',layers(m,.12))):
        q=q[(q[:,:,2].max(1)>1)]; f=open(n,'wb'); f.write(struct.pack('<ii16d',0,len(q),*[0]*16)+q.astype('<f8').tobytes()); f.close(); print(n,len(q))
    J=[(c,.3,0,0,'slope_L.bin') for c in(.02,.04,.055,.08)]+[(.055,.3,0,0,'slope_12.bin'),(.04,.3,0,0,'slope_12.bin'),(.055,.3,-1,0,'slope_L.bin'),(.055,2.1,0,0,'slope_L.bin')]
    with Pool(4) as p:
        for a,R in p.imap(sim,J,chunksize=1): print('drag %g mass %g tilt %g %s'%(a[0],a[1],a[2],a[4]),'| balls home of 4 at 3/5/7/9 deg: castle groove',[sum(R[37,d]) for d in sp.SL],'flatter groove',[sum(R[20,d]) for d in sp.SL],flush=True)
