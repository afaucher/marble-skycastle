from test_wave import *
import sys
B = dict(inc=22, W=9, sl=8, rpm=60, ph=60)
T = [dict(tx=1, mu=.25), dict(tx=-1, mu=.25), dict(ty=1, mu=.25), dict(ty=-1, mu=.15), dict(tx=1, mu=.35), dict(tx=-1, mu=.15)]
C = [dict(A=6), dict(A=5), dict(A=5, ph=75)]
show([B | c | t for c in C for t in T])
