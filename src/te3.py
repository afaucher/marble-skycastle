from test_entry import *
W=dict(N=9,dc=2.,pr=.6,stop=4,roof=14,gz=12,fl=5,n=6)
show([[('wheel',W|dict(phi=60),32),('wheel',W|dict(phi=50),32)],[('wheel',W|dict(phi=60,gz=16),32),('wheel',W|dict(phi=70),32)]][int(sys.argv[1])])
