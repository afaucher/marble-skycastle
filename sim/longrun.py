import sys; from sweep import *
for f in('L0.bin','L1.bin'):
    t,X,A=load(f); m=metrics(f); L=m['laps']; print(f,'%.0f s'%t[-1],'red laps',sum(L[:14]),'blue',sum(L[14:]),'lost',m['lost'],'stuck',m['stuck'],'jam',m['jam'],'arm angles',np.degrees(A.min(0)).round(1),np.degrees(A.max(0)).round(1))
    still=0
    for i in range(24):
        p=X[::50,i,:3]; q=np.linalg.norm(p[6:]-p[:-6],axis=1)<.5; r=0
        for b in q: r=r+1 if b else 0; still=max(still,r)
    print('  longest any ball waited %.1f s'%(still*.5+3))
