"""Replace J1/J2 (Micro-Fit 3.0, ~8.5 A per contact) with Phoenix MKDS 3 terminal blocks (24 A per pole).

  python swap_connectors.py <board.kicad_pcb>        (KiCad's Python; edits the board in place)

The new footprints keep the schematic link (path) of the old ones and sit on the same board edge with the
wire entry facing out. Pin order: J1 1 = PGND, 2 = VIN (north to south); J2 1 = PH_A, 2 = PH_B, 3 = PH_C
(west to east), which is the order of the pours, so the schematic symbols are mirrored to match.
The VIN/PGND and phase pours are stretched to cover the new pads (5.08 mm pitch instead of 3.0 mm).
"""
import sys

import pcbnew

LIB = "C:/Program Files/KiCad/10.0/share/kicad/footprints/TerminalBlock_Phoenix.pretty"
NEW = {
    "J1": ("TerminalBlock_Phoenix_MKDS-3-2-5.08_1x02_P5.08mm_Horizontal", "Phoenix Contact 1711725",
           {"1": "PGND", "2": "VIN"}),
    "J2": ("TerminalBlock_Phoenix_MKDS-3-3-5.08_1x03_P5.08mm_Horizontal", "Phoenix Contact 1711738",
           {"1": "/PH_A", "2": "/PH_B", "3": "/PH_C"}),
}
# pad 1 position and orientation. Wire entry is the footprint's +y side: 0 deg faces down (J2 at the bottom
# edge, y = 90), 270 deg faces left (J1 at the left edge, x = 0). J2's courtyard reaches the edge exactly; J1's front
# overhangs the edge by 0.8 mm (usual for terminal blocks) so its back clears D1 and C10.
PLACE = {"J1": (4.5, 16.42, 270), "J2": (48.42, 84.2, 0)}

# Pour outlines: (net, old point) -> new point, applied to the F.Cu and B.Cu zones of that net
ZONE_MOVES = {
    "/PH_A": {(51.6, 82.2): (51.6, 85.6), (49.4, 82.2): (47.0, 85.6), (49.4, 76.0): (47.0, 76.0)},
    "/PH_B": {(54.7, 82.2): (54.7, 85.6), (52.3, 82.2): (52.3, 85.6)},
    "/PH_C": {(57.6, 76.0): (60.0, 76.0), (57.6, 82.2): (60.0, 85.6), (55.4, 82.2): (55.4, 85.6)},
    "VIN": {(7.5, 19.6): (3.0, 19.6), (7.5, 23.0): (3.0, 23.0)},
    "PGND": {(7.5, 6.4): (3.0, 6.4), (7.5, 19.0): (3.0, 19.0)},
}


GRAVE = []


def mm(v):
    return round(pcbnew.ToMM(v), 2)


def main(path):
    b = pcbnew.LoadBoard(path)
    for ref, (name, mpn, nets) in NEW.items():
        old = b.FindFootprintByReference(ref)
        f = pcbnew.FootprintLoad(LIB, name)
        f.SetFPID(pcbnew.LIB_ID("TerminalBlock_Phoenix", name))
        f.SetReference(ref)
        f.SetValue(old.GetValue())
        f.SetPath(old.GetPath())
        f.SetField("MPN", mpn)
        mf = next(fl for fl in f.GetFields() if fl.GetName() == "MPN")
        mf.SetVisible(False)                        # data only: SetField makes a visible silk text otherwise
        mf.SetLayer(pcbnew.F_Fab)
        x, y, ang = PLACE[ref]
        f.SetOrientationDegrees(ang)
        f.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
        for p in f.Pads():
            p.SetNet(b.FindNet(nets[p.GetNumber()]))
        b.Remove(old)
        GRAVE.append(old)
        b.Add(f)
        print(ref, name, [(p.GetNumber(), p.GetNetname(), (mm(p.GetPosition().x), mm(p.GetPosition().y))) for p in f.Pads()])
    for z in b.Zones():
        moves = ZONE_MOVES.get(z.GetNetname())
        if not moves or z.GetIsRuleArea() or not (z.IsOnLayer(pcbnew.F_Cu) or z.IsOnLayer(pcbnew.B_Cu)):
            continue
        ol = z.Outline().Outline(0)
        n = 0
        for i in range(ol.PointCount()):
            pt = ol.CPoint(i)
            new = moves.get((mm(pt.x), mm(pt.y)))
            if new:
                ol.SetPoint(i, pcbnew.VECTOR2I(pcbnew.FromMM(new[0]), pcbnew.FromMM(new[1])))
                n += 1
        print("zone", z.GetNetname(), b.GetLayerName(z.GetFirstLayer()), "points moved", n, "of", len(moves))
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    b.Save(path)


if __name__ == "__main__":
    main(sys.argv[1])
