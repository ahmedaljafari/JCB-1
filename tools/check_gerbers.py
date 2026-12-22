"""Last check on what the fab gets: every pad flashed in the copper Gerbers (X2 attributes) against the schematic netlist."""
import os
import re
import sys

R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../JCB-1/")
pads = {}
for f in ("JCB-1-F_Cu.gtl", "JCB-1-B_Cu.gbl"):
    net = pin = None
    for m in re.finditer(r"%TO\.P,([^,*]+),([^,*]*)[^*]*\*%|%TO\.N,([^*]*)\*%|%TD(\.[PN])?[^*]*\*%|D03\*|G36\*", open(R + "fab/gerber/" + f, encoding="utf-8").read()):
        s = m[0]
        if m[1]:
            pin = (m[1], m[2])
        elif s.startswith("%TO.N"):
            net = m[3]
        elif s.startswith("%TD"):
            pin, net = (None if m[4] != ".N" else pin), (None if m[4] != ".P" else net)
        elif pin:
            pads[pin] = net
want = {}
for blk in re.split(r"\(net\s+\(code", open(R + "JCB-1.net", encoding="utf-8").read())[1:]:
    name = re.search(r'\(name "([^"]*)"', blk)[1]
    for r, p in re.findall(r'\(node\s+\(ref "([^"]+)"\)\s+\(pin "([^"]+)"', blk):
        want[r, p] = name
missing = [k for k in want if k not in pads]
bad = [(k, want[k], pads[k]) for k in want if k in pads and pads[k] != want[k] and not (want[k].startswith("unconnected") and pads[k] in ("N/C", want[k]))]
print(f"{len(want)} netlist pins, {len(pads)} Gerber pads, {len(missing)} missing {missing[:8]}, {len(bad)} on the wrong net {bad[:8]}")
sys.exit(bool(missing or bad))
