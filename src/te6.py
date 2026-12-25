from test_entry import *
W=dict(N=9,dc=.95,pr=.7,stop=-3,roof=14,gz=12,fl=5,n=5)
show([[('wheel',W|dict(phi=60,rake=45),30)],[('wheel',W|dict(phi=60,rake=35,dc=0),30)],[('wheel',W|dict(phi=75,rake=30),30)],[('wheel',W|dict(phi=90,rake=20),30)]][int(sys.argv[1])])
