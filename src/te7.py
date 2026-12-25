from test_entry import *
W=dict(N=9,dc=-1.5,pr=.7,stop=-3,roof=14,gz=12,fl=5,n=5,off=20)
show([[('wheel',W|dict(phi=90,rake=12),30)],[('wheel',W|dict(phi=75,rake=27),30)],[('wheel',W|dict(phi=90,rake=12,off=0),30)],[('wheel',W|dict(phi=80,rake=22,dc=-2.5),30)]][int(sys.argv[1])])
