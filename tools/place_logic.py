"""Placement of the logic side (x > 73 mm): export the problem for place_logic.c, or apply its result.

  python place_logic.py export <board> <problem.txt>
  python place_logic.py apply  <board> <result.txt> <out board>
Each decoupling / filter / load capacitor is tied to the IC pin it serves (PAIRS), so it is placed against it.
Connectors, isolators and the parts on the isolated sides stay where they are.
"""
import sys

import pcbnew

FIXED = {"J3", "J4", "J5", "J6", "J8", "J9", "J10", "U12", "U13", "U15", "H1", "H2", "H3", "H4", "H5", "H6",
         "C44", "C46", "R33", "R34", "R35", "R36", "C70", "C71", "C72", "C73", "FB2", "FB3", "JP1", "R55", "R56"}
PLANES = {"GND", "AGND", "+3V3D", "+3V3A", "PGND", "VBUS", "GND_ISO", "GND_FIELD"}
FT = {"U9", "U14", "U16", "R52", "R53"} | {f"C{i}" for i in range(52, 67)} | {f"R{i}" for i in range(40, 52)}
# (capacitor, its supply net, IC, IC pin, weight)
PAIRS = [("C27", "+3V3D", "U1", "1", 6), ("C28", "+3V3D", "U1", "16", 6), ("C29", "+3V3D", "U1", "32", 6),
         ("C30", "+3V3D", "U1", "48", 6), ("C31", "+3V3D", "U1", "64", 5),
         ("C32", "+3V3A", "U1", "29", 6), ("C33", "+3V3A", "U1", "28", 5),
         ("C35", "HSE_IN", "Y1", "1", 3), ("C36", "HSE_OUT", "Y1", "3", 3), ("C34", "NRST", "U1", "7", 1),
         ("C37", "ISNS_A", "U1", "12", 1.5), ("C38", "ISNS_B", "U1", "13", 1.5), ("C39", "ISNS_C", "U1", "14", 1.5),
         ("C40", "VBUS_SNS", "U1", "8", 1.5), ("C41", "NTC_SNS", "U1", "9", 1.5),
         ("C42", "+3V3D", "U10", "1", 4), ("C43", "+3V3D", "U11", "5", 4),
         ("C45", "+3V3D", "U12", "1", 5), ("C47", "+3V3D", "U13", "1", 5),
         ("C48", "+3V3D", "U6", "11", 5), ("C49", "+3V3D", "U6", "12", 3),
         ("C50", "+3V3D", "U7", "8", 5), ("C51", "+3V3D", "U8", "8", 5),
         ("C52", "ADC_CAP", "U9", "24", 7), ("C53", "+3V3A", "U9", "15", 7), ("C54", "+3V3A", "U9", "15", 4),
         ("C55", "+3V3D", "U9", "26", 7), ("C62", "+5V_A", "U14", "2", 5), ("C65", "+5V_A", "U16", "5", 5),
         ("C63", "REF_NR", "U14", "5", 4), ("C64", "VREF_2V5", "U14", "6", 4), ("C66", "VEXC", "U16", "1", 3),
         ("C67", "+3V3D", "U15", "1", 5), ("C69", "+5V", "U15", "9", 6), ("C68", "+5V", "U15", "9", 4),
         ("C23", "+5V", "U4", "1", 4), ("C24", "+3V3D", "U4", "5", 4), ("C25", "+5V_A", "U5", "1", 4),
         ("C26", "+3V3A", "U5", "5", 4)]
for ch, (p, n) in enumerate((("29", "30"), ("32", "31"), ("1", "2"), ("4", "3"), ("5", "6"), ("8", "7"))):
    PAIRS += [(f"C{56 + ch}", f"AIN{ch}P", "U9", p, 4), (f"C{56 + ch}", f"AIN{ch}N", "U9", n, 4)]
NETW = {"HSE_IN": 4, "HSE_OUT": 4, "VEXC": 0.4, "ADC_CLKIN": 1.5, "SPI1_SCK": 1.2, "BRAKE_G": 1.5}
GAP = 0.3
MARGIN = {"U1": 0.8, "U9": 0.7, "U10": 0.5}          # extra room for escapes; the paired capacitors may use it


def nm(p):
    return p.GetNetname().lstrip("/")


def export(board, out):
    b = pcbnew.LoadBoard(board)
    mm = pcbnew.ToMM
    fps = {f.GetReference(): f for f in b.GetFootprints()}
    parts = [r for r, f in fps.items() if mm(f.GetPosition().x) > 73.2 or r in ("U3", "R21", "R22", "R23", "C16", "R3", "L1", "RT1", "R10", "NT1", "NT2")]
    idx = {r: i for i, r in enumerate(parts)}
    nets, lines = {}, []
    for r in parts:
        f = fps[r]
        rot0, pos0 = f.GetOrientationDegrees(), f.GetPosition()
        fixed = r in FIXED or mm(pos0.x) < 73.2
        f.SetPosition(pcbnew.VECTOR2I(0, 0))
        f.SetOrientationDegrees(0)
        bb = f.GetCourtyard(pcbnew.F_CrtYd).BBox()
        if r == "U1":                                  # courtyard box, corners are free anyway
            pass
        box = [mm(v) for v in (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())]
        pads = [p for p in f.Pads() if p.GetNumber() and nm(p) and not nm(p).startswith("unconnected")]
        for k, p in enumerate(pads):
            nets.setdefault(nm(p), []).append((idx[r], k))
        zone = 1 if r in FT else (2 if r in ("U5", "C25", "C26", "FB1", "R31", "C32", "C33") else 0)
        lines.append(f"{r} {int(fixed)} {mm(pos0.x)} {mm(pos0.y)} {round(rot0 / 90) % 4} {zone} {MARGIN.get(r, 0)} "
                     + " ".join(f"{v:.3f}" for v in box) + f" {len(pads)} "
                     + " ".join(f"{mm(p.GetPosition().x):.3f} {mm(p.GetPosition().y):.3f}" for p in pads))
    netl = []
    for n, pins in nets.items():
        if n in PLANES or len({p for p, _ in pins}) < 2:
            continue
        netl.append(f"{NETW.get(n, 1.0)} {len(pins)} " + " ".join(f"{a} {k}" for a, k in pins))
    padidx = lambda r, test: next(k for k, p in enumerate(p for p in fps[r].Pads() if p.GetNumber() and nm(p) and not nm(p).startswith("unconnected")) if test(p))
    prs = []
    for c, net, ic, pin, w in PAIRS:
        prs.append(f"{idx[c]} {padidx(c, lambda p: nm(p) == net)} {idx[ic]} {padidx(ic, lambda p: p.GetNumber() == pin)} {w}")
    open(out, "w").write(f"{len(parts)}\n" + "\n".join(lines) + f"\n{len(netl)}\n" + "\n".join(netl) + f"\n{len(prs)}\n" + "\n".join(prs) + "\n")
    print("parts", len(parts), "nets", len(netl), "pairs", len(prs))


def apply(board, res, out):
    b = pcbnew.LoadBoard(board)
    for ln in open(res):
        r, x, y, a = ln.split()
        f = b.FindFootprintByReference(r)
        f.SetOrientationDegrees(90 * int(a))
        f.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(float(x)), pcbnew.FromMM(float(y))))
    b.Save(out)


if __name__ == "__main__":
    {"export": export, "apply": apply}[sys.argv[1]](*sys.argv[2:])
