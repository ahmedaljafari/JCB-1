"""Rev B power changes on the routed board (KiCad's Python): python rev_b_power.py <in.kicad_pcb> <JCB-1.net> <out.kicad_pcb>

Bulk capacitors: 2 x 100 uF electrolytic -> 8 x 47 uF/80 V hybrid. Second pass FET Q9 beside Q7. dv/dt start-up
parts (D6, Q10, C80, R59). Two M3 holes (H5, H6) for a heatsink under the bridge. Values/MPNs from netlist.py.
"""
import math
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_pcb  # noqa: E402
import netlist as src  # noqa: E402

F, B = pcbnew.F_Cu, pcbnew.B_Cu
GRAVE = []
mm = gen_pcb.mm
CAPS = {r: (15.5 if i % 2 == 0 else 29.4, 44.2 + 11.5 * (i // 2)) for i, r in enumerate(src.BULK)}
NEW = {"Q9": (27.0, 12.0, 180), "R58": (30.2, 7.5, 270),
       "D6": (31.2, 26.6, 0), "Q10": (31.2, 29.8, 0), "C80": (35.6, 27.2, 270), "R59": (27.2, 32.0, 0),
       "H5": (34.6, 35.1, 0), "H6": (68.5, 80.5, 0)}
NEW.update({r: (x, y, 0) for r, (x, y) in CAPS.items()})


def set_mpn(fp, mpn):
    fp.SetField("MPN", mpn)
    f = next(f for f in fp.GetFields() if f.GetName() == "MPN")
    f.SetVisible(False)
    f.SetLayer(pcbnew.F_Fab)


def main(path, netfile, out):
    comps, nets_list = gen_pcb.read_netlist(netfile)
    mpn = {c["ref"]: c["mpn"] for c in src.COMPONENTS}
    b = pcbnew.LoadBoard(path)
    for name, _ in nets_list:
        if b.FindNet(name) is None:
            b.Add(pcbnew.NETINFO_ITEM(b, name))
    net = {n: b.FindNet(n) for n, _ in nets_list}
    N = lambda s: net.get("/" + s) or net[s]
    pin_net = {(r, p): n for n, nodes in nets_list for r, p in nodes}

    for t in list(b.GetTracks()):                   # old bulk-capacitor vias
        x, y = pcbnew.ToMM(t.GetPosition().x), pcbnew.ToMM(t.GetPosition().y)
        if x < 37 and y > 36:
            b.Remove(t)
            GRAVE.append(t)
    for ref in ("C1", "C2"):
        f = b.FindFootprintByReference(ref)
        b.Remove(f)
        GRAVE.append(f)
    for ref, (x, y, rot) in NEW.items():
        c = comps[ref]
        lib, name = c["footprint"].split(":", 1)
        f = pcbnew.FootprintLoad(os.path.join(gen_pcb.FP_DIR, lib + ".pretty"), name)
        f.SetFPID(pcbnew.LIB_ID(lib, name))
        f.SetReference(ref)
        f.SetValue(c["value"])
        set_mpn(f, mpn.get(ref, ""))
        f.SetPath(pcbnew.KIID_PATH("/" + c["tstamp"]))
        f.SetSheetname("/")
        f.SetSheetfile("JCB-1.kicad_sch")
        f.SetOrientationDegrees(rot)
        f.SetPosition(mm(x, y))
        for p in f.Pads():
            n = pin_net.get((ref, p.GetNumber()))
            if n:
                p.SetNet(net[n])
        b.Add(f)
    for ref in ("D1", "C9", "R9"):
        f = b.FindFootprintByReference(ref)
        f.SetValue(comps[ref]["value"])
        set_mpn(f, mpn[ref])

    def via(x, y, n):
        v = pcbnew.PCB_VIA(b)
        v.SetPosition(mm(x, y))
        v.SetWidth(pcbnew.FromMM(0.8))
        v.SetDrill(pcbnew.FromMM(0.4))
        v.SetNet(N(n))
        b.Add(v)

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

    # each capacitor pad: a small pour with 5 vias to its planes (VBUS In3, PGND In1/In4)
    for ref in CAPS:
        for p in b.FindFootprintByReference(ref).Pads():
            x, y = pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y)
            n = p.GetNetname().lstrip("/")
            pour(n, F, gen_pcb.rect(x - 2.4, y - 3.1, x + 2.4, y + 3.1))
            for dy in (-2.4, 2.4):
                for dx in (-1.2, 0.0, 1.2):
                    via(x + dx, y + dy, n)
    # Q9: the VSNS and VBUS pours reach up beside Q7
    for layer in (F, B):
        for z in list(b.Zones()):
            if z.IsOnLayer(layer) and not z.GetIsRuleArea() and z.GetLayerSet().CuStack().size() == 1:
                q = z.Outline().Outline(0).CPoint(0)
                q = (round(pcbnew.ToMM(q.x), 2), round(pcbnew.ToMM(q.y), 2))
                nm = z.GetNetname().lstrip("/")
                if (nm, q) in (("VSNS", (21.0, 18.9)), ("VBUS", (29.3, 19.95))):
                    b.Remove(z)
                    GRAVE.append(z)
        pour("VSNS", layer, [(21.0, 9.9), (28.4, 9.9), (28.4, 23.1), (21.0, 23.1)])
        pour("VBUS", layer, [(29.3, 10.95), (35.6, 10.95), (35.6, 23.6), (29.3, 23.6), (29.3, 19.95), (31.7, 19.95),
                             (31.7, 14.6), (29.3, 14.6)])
    for x in (24.6, 25.95, 27.3):
        for y in (10.8, 12.0, 13.2):
            via(x, y, "VSNS")
    for x in (32.4, 33.6, 34.8):
        for y in (11.8, 13.0, 14.2):
            via(x, y, "VBUS")
    for i in (5, 6):                                 # keep-out ring round the heatsink screws, all layers
        x, y = NEW[f"H{i}"][:2]
        k = pcbnew.ZONE(b)
        k.SetIsRuleArea(True)
        k.SetDoNotAllowZoneFills(True)
        k.SetDoNotAllowTracks(True)
        k.SetDoNotAllowVias(True)
        k.SetDoNotAllowPads(False)
        k.SetDoNotAllowFootprints(False)
        k.SetLayerSet(pcbnew.LSET.AllCuMask())
        o = k.Outline()
        o.NewOutline()
        for j in range(24):
            a = math.pi * j / 12
            o.Append(pcbnew.FromMM(x + 3.4 * math.cos(a)), pcbnew.FromMM(y + 3.4 * math.sin(a)))
        b.Add(k)
    b.Save(out)


if __name__ == "__main__":
    main(*sys.argv[1:4])
