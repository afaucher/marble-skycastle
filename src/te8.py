from test_entry import *
W=dict(N=9,dc=-1.5,pr=.7,stop=-2,gz=12,fl=5,n=5,off=-6,chk=1,grv=1,phi=90,rake=12)
S=dict(rf=11.4,rd=13,stop=2.6,ck=1,gz=3.4,fw=4.6,fh=8,n=5,core=7.6)
J=dict(a=('wheel',W,29),b=('wheel',W|dict(tx=1,mu=.35),29),c=('wheel',W|dict(tx=-1,mu=.15),29),d=('wheel',W|dict(ty=1,mu=.25),29),e=('wheel',W|dict(ty=-1,mu=.35),29),
 s=('screw',S|dict(tx=1,mu=.35),36),t=('screw',S|dict(tx=-1,mu=.15),36),u=('screw',S|dict(ty=1,mu=.25),36),v=('screw',S|dict(ty=-1,mu=.35),36))
J['w']=('screw',S|dict(rf=11.7,ty=-1,mu=.35),36)
J['x']=('screw',S|dict(fw=5.,ty=-1,mu=.35),36)
if __name__=='__main__':
    r=go(J[sys.argv[1]]); print(sys.argv[1],r[0][1],'up %d climbing %d lost %d of %d stall %.1f torque %.2f pk %.1f'%(r[1],r[2],r[3],r[4],r[8],r[6],r[7]),r[5])
