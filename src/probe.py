from sim import *
xml,vis=build(); m=mujoco.MjModel.from_xml_string(xml); d=mujoco.MjData(m); phases(m,d)
for n in ('U1','D1','CAM','SCREW'): d.actuator(n).ctrl[0]=vis['drive'][n]
for i in range(len(vis['wave']['px'])): d.joint('P%d'%i).qpos[0]=WA
for k in range(4001):
    mujoco.mj_step(m,d)
    if k%500==0: print(round(d.time,2),'cam',round(d.joint('CAM').qpos[0],2),[round(d.joint('P%d'%i).qpos[0],1) for i in range(8)],'tq',round(d.actuator('CAM').force[0]/1e6,2), 'b0',d.body('b0').xpos.round(1))
print(vis['wave'])
