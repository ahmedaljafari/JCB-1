"""Rev C: reverse-polarity FETs in the supply return (KiCad's Python): rev_c_reverse.py <rev B board> <JCB-1.net> <out>

J1 pin 1 becomes VIN_N; Q11 and Q12 (gate parts R60, D7) join it to PGND. D1 moves down 2 mm to make room above J1.
"""
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_pcb  # noqa: E402
import netlist as src  # noqa: E402

F, B, In2 = pcbnew.F_Cu, pcbnew.B_Cu, pcbnew.In2_Cu
mm = gen_pcb.mm
NEW = {"Q11": (9.95, 5.1, 270), "Q12": (15.75, 5.1, 270), "D7": (19.3, 11.1, 90), "R60": (19.3, 15.5, 90)}
GRAVE = []


def main(path, netfile, out):
    comps, nets = gen_pcb.read_netlist(netfile)
    mpn = {c["ref"]: c["mpn"] for c in src.COMPONENTS}
    b = pcbnew.LoadBoard(path)
    for n, _ in nets:
        if b.FindNet(n) is None:
            b.Add(pcbnew.NETINFO_ITEM(b, n))
    N = lambda s: b.FindNet("/" + s) or b.FindNet(s)
    pin_net = {(r, p): n for n, nodes in nets for r, p in nodes}
    for t in list(b.GetTracks()):                    # PGND vias of the old J1 pour
        q = t.GetPosition()
        if t.GetNetname() == "PGND" and q.x < 12.5e6 and q.y < 16e6:
            b.Remove(t)
            GRAVE.append(t)
    for z in list(b.Zones()):
        bb = z.GetBoundingBox()
        if z.GetNetname() == "PGND" and bb.GetRight() < 17e6 and bb.GetBottom() < 20e6:
            b.Remove(z)
            GRAVE.append(z)
    b.FindFootprintByReference("D1").SetPosition(mm(14.5, 14.0))
    for p in b.FindFootprintByReference("J1").Pads():
        if p.GetNumber() == "1":
            p.SetNet(N("VIN_N"))
    for ref, (x, y, rot) in NEW.items():
        c = comps[ref]
        lib, name = c["footprint"].split(":", 1)
        f = pcbnew.FootprintLoad(os.path.join(gen_pcb.FP_DIR, lib + ".pretty"), name)
        f.SetFPID(pcbnew.LIB_ID(lib, name))
        f.SetReference(ref)
        f.SetValue(c["value"])
        f.SetField("MPN", mpn[ref])
        m = next(m for m in f.GetFields() if m.GetName() == "MPN")
        m.SetVisible(False)
        m.SetLayer(pcbnew.F_Fab)
        f.SetPath(pcbnew.KIID_PATH("/" + c["tstamp"]))
        f.SetSheetname("/")
        f.SetSheetfile("JCB-1.kicad_sch")
        f.SetOrientationDegrees(rot)
        f.SetPosition(mm(x, y))
        for p in f.Pads():
            if (ref, p.GetNumber()) in pin_net:
                p.SetNet(b.FindNet(pin_net[ref, p.GetNumber()]))
        b.Add(f)

    def via(x, y, n, d=0.8, h=0.4):
        v = pcbnew.PCB_VIA(b)
        v.SetPosition(mm(x, y))
        v.SetWidth(pcbnew.FromMM(d))
        v.SetDrill(pcbnew.FromMM(h))
        v.SetNet(N(n))
        b.Add(v)

    def track(n, layer, w, *pts):
        for p, q in zip(pts, pts[1:]):
            t = pcbnew.PCB_TRACK(b)
            t.SetStart(mm(*p))
            t.SetEnd(mm(*q))
            t.SetLayer(layer)
            t.SetWidth(pcbnew.FromMM(w))
            t.SetNet(N(n))
            b.Add(t)

    def pour(n, layer, pts):
        z = pcbnew.ZONE(b)
        z.SetLayer(layer)
        z.SetNet(N(n))
        z.SetAssignedPriority(1)
        o = z.Outline()
        o.NewOutline()
        for x, y in pts:
            o.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
        z.SetLocalClearance(pcbnew.FromMM(0.3))
        z.SetMinThickness(pcbnew.FromMM(0.2))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        b.Add(z)

    for layer in (F, B):
        pour("VIN_N", layer, [(7.4, 3.6), (18.2, 3.6), (18.2, 8.5), (11.0, 8.5), (11.0, 19.0), (3.0, 19.0), (3.0, 7.2), (7.4, 7.2)])
        pour("PGND", layer, [(7.3, 0.5), (20.4, 0.5), (20.4, 12.3), (11.7, 12.3), (11.7, 9.15), (18.85, 9.15), (18.85, 2.95), (7.3, 2.95)])
    for cx in (9.95, 15.75):
        for dx in (-1.35, 0.0, 1.35):
            for y in (4.9, 6.1, 7.3):
                via(cx + dx, y, "VIN_N")
    for x in (9.4, 10.4, 11.4, 12.4, 15.2, 16.2, 17.2, 18.2):
        via(x, 1.0, "PGND")
    for x in (19.2, 20.0):
        for y in range(1, 8):
            via(x, float(y), "PGND")
    for x, y in ((12.2, 10.0), (12.2, 11.4), (16.9, 10.0), (16.9, 11.4)):
        via(x, y, "PGND")
    for x in (8.045, 13.845):                        # gates: up from the pad, then In2
        track("RP_GATE", F, 0.2, (x, 2.2), (x, 1.05))
        via(x, 1.05, "RP_GATE", 0.45, 0.2)
        track("RP_GATE", In2, 0.2, (x, 1.05), (x, 3.2))
    track("RP_GATE", In2, 0.2, (8.045, 3.2), (13.845, 3.2), (18.4, 3.2), (18.4, 12.7), (19.3, 13.6))
    via(19.3, 13.6, "RP_GATE", 0.45, 0.2)
    track("RP_GATE", F, 0.2, (19.3, 12.75), (19.3, 14.6))
    track("VIN", F, 0.2, (19.3, 16.3), (16.0, 16.3))
    b.Save(out)


if __name__ == "__main__":
    main(*sys.argv[1:4])
