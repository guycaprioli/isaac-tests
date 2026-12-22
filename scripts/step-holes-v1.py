"""Lists every circle of a STEP file's largest part: radius, centre (x, z), y levels.

Fixed 2026-12-22: a hole's edge is often two half circles, and `Center()` of a half circle is the middle of the ARC, not
of the circle. One round hole was printed as two, a "slot". `arcCenter()` is the circle's own centre.
"""
import sys, cadquery as cq
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TopLoc import TopLoc_Location
doc = TDocStd_Document(TCollection_ExtendedString("d")); r = STEPCAFControl_Reader(); r.ReadFile(sys.argv[1]); r.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); labels = TDF_LabelSequence(); st.GetFreeShapes(labels)
root = labels.Value(1); comps = TDF_LabelSequence(); st.GetComponents_s(root, comps)
best = None
for i in range(1, comps.Length()+1):
    c = comps.Value(i); loc = st.GetLocation_s(c); ref = TDF_Label(); st.GetReferredShape_s(c, ref)
    s = cq.Shape.cast(st.GetShape_s(ref).Moved(loc))
    if best is None or s.Volume() > best.Volume(): best = s
s = best; bb = s.BoundingBox()
print(f"plate bbox x[{bb.xmin:.2f},{bb.xmax:.2f}] y[{bb.ymin:.2f},{bb.ymax:.2f}] z[{bb.zmin:.2f},{bb.zmax:.2f}] vol {s.Volume():.0f} faces {len(s.Faces())}")
seen = {}
for e in s.Edges():
    if e.geomType() == "CIRCLE":
        c = e.arcCenter(); k = (round(e.radius(), 2), round(c.x, 2), round(c.z, 2)); seen.setdefault(k, set()).add(round(c.y, 2))
for k in sorted(seen, key=lambda k: (-k[0], k[1], k[2])):
    if k[0] >= 1.2: print(f"r={k[0]:5.2f} (d {2*k[0]:5.2f}) at x={k[1]:7.2f} z={k[2]:8.2f}  y-levels {sorted(seen[k])}")
# plane faces normals and areas (to see bends)
import collections
pl = collections.Counter()
for f in s.Faces():
    if f.geomType() == "PLANE":
        n = f.normalAt(); pl[(round(n.x,1), round(n.y,1), round(n.z,1))] += f.Area()
print("plane normals -> area mm2:", {k: round(v) for k, v in pl.items()})
