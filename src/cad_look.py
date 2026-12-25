import sys, glob, numpy as np, trimesh, re
D = '/home/user/marble/cad_dl/x/CyberBrick Module CAD Models/'
for f in sorted(glob.glob(D+'**/*.[sS][tT][lL]', recursive=True)):
    if 'Spring' in f or 'Tire' in f: continue
    m = trimesh.load(f, force='mesh'); print(np.round(m.extents, 2), f.split('/')[-1][:80])
import cadquery as cq
from OCP.GeomAbs import GeomAbs_Cylinder
for n in ('030 Micro DC Motor with SH1.0-LA024 .stp', '030 Micro DC Motor with SH1.0 - Reducer-LA024.stp'):
    p = D+'030 Micro DC Motor with SH1.0-LA024/'+n; s = open(p, errors='replace').read(); print('\n==', n, sorted(set(re.findall(r"PRODUCT\('([^']*)'", s))))
    w = cq.importers.importStep(p)
    for i, o in enumerate(w.solids().vals()):
        b = o.BoundingBox(); cy = {}
        for q in o.Faces():
            if q.geomType() == 'CYLINDER':
                c = q._geomAdaptor().Cylinder(); a = c.Axis(); d = a.Direction(); l = a.Location()
                k = (round(c.Radius(), 2), tuple(round(abs(v)) for v in (d.X(), d.Y(), d.Z())), tuple(round(v, 1) for v in (l.X(), l.Y(), l.Z()))); cy[k[:2]] = cy.get(k[:2], 0)+1
        print(i, 'min', np.round([b.xmin, b.ymin, b.zmin], 2), 'size', np.round([b.xlen, b.ylen, b.zlen], 2), 'vol %.0f' % o.Volume(), 'faces', len(o.Faces()), 'cyl r/axis:n', sorted(cy.items())[-7:])
