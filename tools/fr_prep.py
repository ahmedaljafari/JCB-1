"""Strip the logic wiring and write a Freerouting DSN (KiCad's Python):
  fr_prep.py <board> <stripped board> <out.dsn> [open inner layers, e.g. In4.Cu]
Kept and protected: power stage, gate, Kelvin/shunt, buck, hot-swap and isolated-side copper. All else is rerouted.
The DSN gets the isolation keep-outs (4 mm STO field, 8 mm CAN) that Specctra cannot express, 0.45/0.2 mm signal
vias, plane layers closed to tracks, and 0.4 mm bias widths for PGND/VBUS (load current stays in the pours)."""
import re
import sys

import pcbnew

KEEP = re.compile(r"^(VIN|VSNS|HS_.*|PH_.|SRC_.|G_..|G[HL].|BUCK_.*|VGLS|CP[HL]|VCP|DRV_DVDD|STO_._(24V|IN|SNS)|CAN[HL]|CAN_TH|CAN_MID|VISO.*|GND_ISO.*|GND_FIELD)$")
# The left edges sit just past the centre of the isolators' logic pads, so a track can end there; fr_import.py then clips it back.
BARRIERS = [("FIELD", 99800, -50100, 123600, -21500), ("ISO", 97750, -97600, 127600, -41900)]
WIDTH = {"SUPPLY": (300, 150, "Via[0-5]_600:300_um", ["+5V", "+5V_A", "+5V_ENC", "+3V3D", "GND", "BRAKE_N"]),
         "PWRTAP": (400, 200, "Via[0-5]_600:300_um", ["PGND", "VBUS"])}
SMALL = "Via[0-5]_450:200_um"


def main(board, stripped, dsn, opened=""):
    b = pcbnew.LoadBoard(board)
    grave = []
    for t in list(b.GetTracks()):
        n = t.GetNetname().lstrip("/")
        x = pcbnew.ToMM(max(t.GetStart().x, t.GetEnd().x) if t.GetClass() != "PCB_VIA" else t.GetPosition().x)
        if KEEP.match(n) or (n in ("PGND", "VBUS") and x < 73):
            continue
        b.Remove(t)
        grave.append(t)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    b.Save(stripped)
    pcbnew.ExportSpecctraDSN(b, dsn)
    s = open(dsn, encoding="utf-8").read()
    w = s.index("  (wiring")
    s = s[:w] + s[w:].replace("(type route)", "(type protect)")
    for L in ("In1.Cu", "In3.Cu", "In4.Cu"):
        if L not in opened.split(","):
            s = s.replace(f"(layer {L}\n      (type signal)", f"(layer {L}\n      (type power)")
    ko = "".join(f'    (keepout "barrier_{n}" (rect {L} {a} {c} {d} {e}))\n' for n, a, c, d, e in BARRIERS
                 for L in ("F.Cu", "In2.Cu", "B.Cu", "In4.Cu"))
    def pad(d, h):
        nm = f"Via[0-5]_{d}:{h}_um"
        return "" if f'(padstack "{nm}"' in s else f'    (padstack "{nm}"\n' + "".join(
            f"      (shape (circle {L} {d}))\n" for L in ("F.Cu", "In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu", "B.Cu")) + "      (attach off)\n    )\n"
    i = s.index('    (padstack "Via[0-5]_')
    s = s[:i] + pad(450, 200) + pad(600, 300) + pad(800, 400) + s[i:]
    m = re.search(r'    \(via "Via\[0-5\]_[^\n]*\)\n', s)
    s = s[:m.start()] + ko + f'    (via "{SMALL}" "Via[0-5]_600:300_um" "Via[0-5]_800:400_um")\n' + s[m.end():]
    moved = {n for v in WIDTH.values() for n in v[3]}
    c0 = s.index("    (class ")
    head, cls = s[:c0], s[c0:]

    def strip(mt):
        toks = re.findall(r'"[^"]*"|\S+', mt.group(2))
        return mt.group(1) + " " + " ".join(t for t in toks if t.strip('"').lstrip("/") not in moved) + "\n      (circuit"
    names = {n: next((t for t in re.findall(r'\(net ("[^"]*"|\S+)', head) if t.strip('"').lstrip("/") == n), None) for n in moved}
    cls = re.sub(r"(    \(class \S+)((?:\s+(?:\"[^\"]*\"|[^\s()]+))*)\s*\(circuit", strip, cls)
    cls = cls.replace("Via[0-5]_600:300_um", SMALL)
    new = "".join(f'    (class {k} {" ".join(names[n] for n in v[3] if names[n])}\n      (circuit\n        (use_via "{v[2]}")\n      )\n'
                  f"      (rule\n        (width {v[0]})\n        (clearance {v[1]})\n      )\n    )\n" for k, v in WIDTH.items())
    open(dsn, "w", encoding="utf-8").write(head + new + cls)
    print("removed", len(grave), "items; classes", re.findall(r"\(class (\S+)", new + cls))


if __name__ == "__main__":
    main(*sys.argv[1:])
