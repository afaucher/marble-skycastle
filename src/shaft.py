import split; from style import *
d=split.load(('trees','tray','lid')); b=split.cut(add([m for n,m in d.items() if n!='rock']),'back')
for z in(44,104,164):
    x=b^M.cylinder(40,2.5,2.5,40).rotate([-90,0,0]).translate([-72,16,z]); print('shaft at z',z,'stone in its way mm3',round(x.volume(),1),[np.round(q.bounding_box(),1).tolist() for q in x.decompose()][:4], '| rock',round((d['rock']^M.cylinder(40,2.5,2.5,40).rotate([-90,0,0]).translate([-72,16,z])).volume(),1))
