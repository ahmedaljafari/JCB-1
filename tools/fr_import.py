"""Import a Freerouting session and clip tracks at the isolators' logic pads: fr_import.py <stripped> <ses> <out> (KiCad's Python).
A track that runs to the centre of a U12/U13/U15 pad would eat into the 4 / 8 mm barrier, so it stops 0.3 mm inside the pad."""
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from merge_ses import open_nets  # noqa: E402


def main(src, ses, out):
    b = pcbnew.LoadBoard(src)
    assert pcbnew.ImportSpecctraSES(b, ses)
    n, grave = 0, []
    pads = [p for r in ("U12", "U13", "U15") for p in b.FindFootprintByReference(r).Pads()
            if p.GetPosition().x < b.FindFootprintByReference(r).GetPosition().x]
    for t in list(b.GetTracks()):
        if t.GetClass() == "PCB_VIA" or t.GetLayer() != pcbnew.F_Cu:
            continue
        for p in pads:
            if p.GetNetname() != t.GetNetname():
                continue
            lim = p.GetBoundingBox().GetLeft() + pcbnew.FromMM(0.3)
            s, e = t.GetStart(), t.GetEnd()
            if not (p.HitTest(s) or p.HitTest(e)) or max(s.x, e.x) <= lim:
                continue
            if min(s.x, e.x) >= lim:
                b.Remove(t)
                grave.append(t)
            else:
                k = (lim - s.x) / (e.x - s.x)
                q = pcbnew.VECTOR2I(int(lim), int(s.y + k * (e.y - s.y)))
                t.SetStart(q) if s.x > lim else t.SetEnd(q)
            n += 1
            break
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    b.Save(out)
    b = pcbnew.LoadBoard(out)
    b.BuildConnectivity()
    print("clipped", n, "| unconnected items", b.GetConnectivity().GetUnconnectedCount(True), sorted(open_nets(b)))


if __name__ == "__main__":
    main(*sys.argv[1:4])
