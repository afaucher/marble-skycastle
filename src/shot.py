import os,sys,time; os.environ['MUJOCO_GL']=sys.argv[1]
import re; from sim import *; from PIL import Image
xml,vis=build()
xml=xml.replace('<worldbody>','<visual><global offwidth="1600" offheight="1400" fovy="32"/><map znear=".05" zfar="20"/><headlight ambient=".45 .45 .45" diffuse=".4 .4 .4"/><quality shadowsize="4096"/></visual><statistic center="0 0 100" extent="250"/><asset><texture type="skybox" builtin="flat" rgb1=".93 .93 .91" rgb2=".93 .93 .91" width="32" height="32"/></asset><worldbody><light pos="-150 -300 500" dir=".3 .55 -.8" directional="true"/><geom type="box" size="125 58 4" pos="0 0 -1" contype="0" conaffinity="0" rgba=".25 .27 .3 1"/>',1)
m=mujoco.MjModel.from_xml_string(xml); d=mujoco.MjData(m); phases(m,d)
nr=0
for g in range(m.ngeom):
    b=m.body(m.geom_bodyid[g]).name; c=(.72,.74,.76,1)
    if b[:1]=='U': c=(.93,.42,.13,1)
    elif b[:1]=='D': c=(.10,.52,.55,1)
    elif b=='SCREW': c=(.95,.72,.15,1)
    elif b=='CAM' or b[:1]=='P': c=(.80,.20,.28,1)
    elif b[:1]=='a': c=(.35,.37,.42,1)
    elif b[:1]=='b': c=(.15,.3,.75,1)
    elif b=='world' and m.geom_type[g]==3 : c=(.72,.74,.76,1)
    if not(b=='world' and m.geom_type[g]==6): m.geom_rgba[g]=c
for n in ('U1','D1','CAM','SCREW'): d.actuator(n).ctrl[0]=vis['drive'][n]
for i in range(len(vis['wave']['px'])): d.joint('P%d'%i).qpos[0]=WA
for _ in range(16000): mujoco.mj_step(m,d)
r=mujoco.Renderer(m,1400,1600,max_geom=8000); cam=mujoco.MjvCamera(); 
def snap(az,el,dist,look,f):
    cam.azimuth,cam.elevation,cam.distance=az,el,dist; cam.lookat[:]=look
    t=time.time(); r.update_scene(d,cam); Image.fromarray(r.render()).save(f); print(f,round(time.time()-t,2))
snap(68,-16,480,(0,0,98),'../out/view_threequarter.png'); snap(90,-4,470,(0,0,98),'../out/view_front.png')
