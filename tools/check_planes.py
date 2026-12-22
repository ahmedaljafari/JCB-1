"""Plane health check (KiCad's Python): check_planes.py <board>. Lists each filled piece of the inner planes with its area and the
number of its own-net vias/through pads. A piece with none is floating copper; a piece with one hangs on a single via."""
import sys

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1])
F = pcbnew.F_Cu
vias = [(t.GetNetCode(), t.GetPosition()) for t in b.GetTracks() if t.GetClass() == "PCB_VIA"]
vias += [(p.GetNetCode(), p.GetPosition()) for f in b.GetFootprints() for p in f.Pads() if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH]
smd = [(p.GetNetCode(), p.GetPosition(), p.GetLayerSet()) for f in b.GetFootprints() for p in f.Pads()]
floating = 0
for z in b.Zones():
    if z.GetIsRuleArea():
        continue
    for ly in z.GetLayerSet().Seq():
        ps = z.GetFilledPolysList(ly)
        for i in range(ps.OutlineCount()):
            o = ps.Outline(i)
            n = sum(1 for c, q in vias if c == z.GetNetCode() and o.PointInside(q, 300000))
            if n == 0 and ly in (pcbnew.F_Cu, pcbnew.B_Cu):
                n = sum(1 for c, q, l in smd if c == z.GetNetCode() and l.Contains(ly) and o.PointInside(q, 300000))
            floating += n == 0
            if n < 2 or ly in (pcbnew.In1_Cu, pcbnew.In3_Cu, pcbnew.In4_Cu):
                bb = o.BBox()
                print(f"{b.GetLayerName(ly):7} {z.GetNetname():10} {abs(o.Area())/1e12:8.1f} mm2  ties {n:3}  at {bb.GetCenter().x/1e6:.1f},{bb.GetCenter().y/1e6:.1f}")
print("floating pieces:", floating)
