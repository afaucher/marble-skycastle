from test_entry import *
S=dict(rf=12.,rd=13,stop=2.6,ck=1,gz=2,fw=5.4,fh=12,n=5,ty=-1,mu=.35)
J=[S|dict(core=8.2),S|dict(core=7.8),S|dict(fh=26),S|dict(core=8.2,fh=5,fw=4.7,gz=5)]
r=go(('screw',J[int(sys.argv[1])],30)); print(r[0][1],'up %d climbing %d lost %d of %d stall %.1f torque %.2f pk %.1f'%(r[1],r[2],r[3],r[4],r[8],r[6],r[7]),r[5])
