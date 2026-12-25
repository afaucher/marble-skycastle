from test_entry import *
W=dict(N=9,dc=.95,pr=.6,stop=-3,roof=14,gz=12,fl=5,n=5)
show([[('wheel',W|dict(phi=60),31)],[('wheel',W|dict(phi=50),31)],[('wheel',W|dict(phi=60,dc=2.),31)],[('wheel',W|dict(phi=90),31)]][int(sys.argv[1])])
