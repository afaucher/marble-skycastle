# The last hanging spots, one by one. big/vault are the finished solids; every line is one place.
big=add(big)
def roadcut(k,xr,zr,sides,v0=-6.9,m=.55):      # underside of a road's vault follows the road's own V instead of hanging flat
    c=T_[k]; c=c[(c[:,0]>xr[0])&(c[:,0]<xr[1])&(c[:,1]>10)&(c[:,2]>zr[0])&(c[:,2]<zr[1])][::3]; t=np.gradient(c[:,:2],axis=0); t/=np.linalg.norm(t,axis=1)[:,None]; n=np.c_[-t[:,1],t[:,0],np.zeros(len(t))]; n*=np.sign(n[:,1])[:,None]
    o=[]
    for s_ in sides:
        pt=[np.array([p+q*u*s_+[0,0,v] for u,v in((-.2 if len(sides)>1 else 0,v0),(8.5,v0+m*8.5),(8.5,-10.5),(-.2 if len(sides)>1 else 0,-10.5))]) for p,q in zip(c,n)]; o+=[M.hull_points(np.r_[a,b]) for a,b in zip(pt,pt[1:])]
    return add(o)
# viaduct over the return bridge
vault-=roadcut('p1',(-12.5,9),(50,66),(1,))+roadcut('p1',(-12.5,-4),(50,66),(-1,))
# foot of a vault poking through a spoke window
vault-=box(-103,-94,15.,20.95,100,112.95)
# vault foot beside the screw's head now lands on the roof 2.6 mm below it
ft=M.hull_points(np.array([(x,y,z) for x in(-23.7,-21.6) for y in(-7.4,-5.) for z in(163.2,167.2)],float)); f2=clr_(ft); print('foot by the screw: gears and balls take %.1f'%(ft.volume()-f2.volume())); vault+=f2
# front end of the viaduct: its underside climbs away from the wall that holds it
vault-=pxz([(-100.6,25.4),(-113.5,30.6),(-113.5,18.8),(-100.6,18.8)],-66,-57)
# loose tongue behind the tipping arms, shoulder of the terrace over the spiral road, hook on the lowest guide
big-=box(49,56.7,9.,13.9,112.3,121)
big-=M.hull_points(np.array([(x,y,z) for x in(102.95,110) for y,z in((20.45,108.5),(24.6,108.5),(24.6,113.4))],float))
big-=pxz([(-35.2,50.6),(-30.5,50.6),(-30.5,56.5)],-7.15,7.15)
# brackets under the two bars that carry the ball over the top wheel
def bracket(P,w):      # P: (x, y, z under, z top)
    return add([M.hull_points(np.array([(x,y+s_*w/2,z) for x,y,a,b in(p,q) for s_ in(1,-1) for z in(a,b)],float)) for p,q in zip(P,P[1:])])
bf=bracket([(-92.5,-6.7,187.9,189.),(-84,-5.6,183.,190.),(-76,-5.6,178.4,190.4),(-69,-5.6,178.4,190.4)],1.6)+M.hull_points(np.array([(x,y,z) for x in(-75,-69) for y,z in((-7.6,176),(-7.6,189.5),(-4.8,178.4),(-4.8,189.5))],float))
bb=bracket([(-96.,3.6,179.6,188.5),(-91,4.9,181.6,189.),(-84,5.5,184.6,189.8),(-72.5,5.6,189.4,190.6)],1.6)
for n_,b_ in(('front',bf),('back',bb)):
    g_=clr_(b_); print(n_,'bracket: gears and balls take %.1f of %.0f'%(b_.volume()-g_.volume(),b_.volume()),[round(q.volume(),1) for q in g_.decompose()]); big+=g_
# tip of the return bridge rests on a small corbel that grows out of its vault
lp=M.hull_points(np.array([(x,y,z) for y in(-1.2,3.8) for x,z in((-32.2,39.3),(-32.2,38.8),(-26.5,39.3),(-26.5,35.8))],float)); l2=clr_(lp); print('corbel: gears and balls take %.1f of %.0f'%(lp.volume()-l2.volume(),lp.volume())); vault+=l2
big=[q for q in big.decompose() if q.volume()>20]; vault=add([q for q in vault.decompose() if q.volume()>4])
