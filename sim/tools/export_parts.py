#!/usr/bin/env python3
"""Split the SolidWorks STEP assembly into a RAIL mesh and one CARRIAGE mesh,
re-oriented for an overhead (hanging) circular gantry.

Output frame ("ring frame", metres):
  origin = centre of the circular rail, at the rail's mid-thickness
  +Z     = up; the rail lies flat in the XY plane and the carriages hang below it
  carriage.stl is posed at angle 0 (sitting on the +X axis); each carriage in
  the SDF is then just this mesh rotated about Z.

Usage: python export_parts.py <assembly.STEP> <meshes_dir>
Needs: pip install cadquery-ocp
Prints a JSON blob with the geometry the SDF generator needs.
"""
import json
import math
import sys

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TopoDS import TopoDS_Compound, TopoDS_Iterator

DEFLECTION = 0.0003  # max mesh chord error in metres


def bbox(shape):
    b = Bnd_Box()
    BRepBndLib.Add_s(shape, b, False)
    lo, hi = b.CornerMin(), b.CornerMax()
    return (lo.X(), lo.Y(), lo.Z()), (hi.X(), hi.Y(), hi.Z())


def center(shape):
    lo, hi = bbox(shape)
    return tuple((a + b) / 2 for a, b in zip(lo, hi))


def children(shape):
    it, out = TopoDS_Iterator(shape), []
    while it.More():
        out.append(it.Value())
        it.Next()
    return out


def compound(shapes):
    c, b = TopoDS_Compound(), BRep_Builder()
    b.MakeCompound(c)
    for s in shapes:
        b.Add(c, s)
    return c


def transformed(shape, trsf):
    return BRepBuilderAPI_Transform(shape, trsf, True).Shape()


def write_stl(shape, path):
    BRepMesh_IncrementalMesh(shape, DEFLECTION, False, 0.3, True)
    w = StlAPI_Writer()
    w.ASCIIMode = False
    w.Write(shape, path)


src, out_dir = sys.argv[1], sys.argv[2]
reader = STEPControl_Reader()
if reader.ReadFile(src) != IFSelect_RetDone:
    sys.exit(f"could not read {src}")
reader.TransferRoots()
parts = children(reader.OneShape())  # sub-assemblies, OpenCascade units = mm


def diag(s):
    lo, hi = bbox(s)
    return math.dist(lo, hi)


# Rail = biggest sub-assembly. Carriage "bases" = sub-assemblies with 6 solids
# (2 plates + 4 sleeves); roller units (21 solids) belong to the nearest base.
rail = max(parts, key=diag)
rest = [p for p in parts if p is not rail]
bases = [p for p in rest if len(children(p)) == 6]
rollers = [p for p in rest if len(children(p)) != 6]
groups = {id(b): [b] for b in bases}
for r in rollers:
    near = min(bases, key=lambda b: math.dist(center(b), center(r)))
    groups[id(near)].append(r)
carriages = [compound(g) for g in groups.values()]

# CAD -> ring frame: move rail centre to origin, rotate -90 deg about X so the
# CAD +Y (the side the carriages stick out on) points DOWN, then mm -> m.
(rx0, ry0, rz0), (rx1, ry1, rz1) = bbox(rail)
c = ((rx0 + rx1) / 2, (ry0 + ry1) / 2, (rz0 + rz1) / 2)
move, rot, scale = gp_Trsf(), gp_Trsf(), gp_Trsf()
move.SetTranslation(gp_Vec(-c[0], -c[1], -c[2]))
rot.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), -math.pi / 2)
scale.SetScaleFactor(0.001)
to_ring = scale.Multiplied(rot.Multiplied(move))

rail_m = transformed(rail, to_ring)
carr_m = [transformed(cg, to_ring) for cg in carriages]

# Angle of every carriage around the ring; put carriage #0 on +X as template.
angles = [math.atan2(center(s)[1], center(s)[0]) for s in carr_m]
order = sorted(range(len(carr_m)), key=lambda i: angles[i] % (2 * math.pi))
spin = gp_Trsf()
spin.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), -angles[order[0]])
template = transformed(carr_m[order[0]], spin)

write_stl(rail_m, f"{out_dir}/rail.stl")
write_stl(template, f"{out_dir}/carriage.stl")

(tx0, ty0, tz0), (tx1, ty1, tz1) = bbox(template)
(qx0, qy0, qz0), (qx1, qy1, qz1) = bbox(rail_m)
info = {
    "rail_bbox": [[qx0, qy0, qz0], [qx1, qy1, qz1]],
    "rail_ring_outer_radii": sorted((bbox(s)[1][0] - bbox(s)[0][0]) / 2 for s in children(rail_m)),
    "carriage_bbox": [[tx0, ty0, tz0], [tx1, ty1, tz1]],
    "carriage_angles_deg": [math.degrees(angles[i]) for i in order],
}
with open(f"{out_dir}/../geometry.json", "w") as f:
    json.dump(info, f, indent=1)
print(json.dumps(info, indent=1))
