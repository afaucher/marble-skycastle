from test_entry import *
W=dict(N=9,dc=2.,pr=.6,stop=4,phi=90,roof=14,gz=12,fl=5,n=6)
show([[('wheel',W,34),('wheel',W|dict(dc=.95),34)],[('wheel',W|dict(gz=8,fl=4),34),('wheel',W|dict(gz=10,fl=4,tx=1,mu=.35),34)]][int(sys.argv[1])])
