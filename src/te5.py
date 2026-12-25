from test_entry import *
W=dict(dc=.95,pr=.6,stop=-3,roof=14,gz=12,fl=5,n=5)
show([[('wheel',W|dict(N=9,phi=60),30)],[('wheel',W|dict(N=9,phi=50),30)],[('wheel',W|dict(N=18,phi=60),30)],[('wheel',W|dict(N=9,phi=90),30)]][int(sys.argv[1])])
