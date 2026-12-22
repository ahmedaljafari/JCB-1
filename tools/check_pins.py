"""Firmware pin map (firmware/src/pins.h) against the schematic source (tools/netlist.py), pin by pin."""
import os
import re
import sys

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, here)
import netlist  # noqa: E402

hw = {k: v for c in netlist.COMPONENTS if c["ref"] == "U1" for k, v in c["conns"].items() if re.fullmatch(r"P[ABC]\d+", k)}
fw = {f"P{p}{n}": net for net, p, n in re.findall(r"P\((\w+), ([ABC]), (\d+),", open(os.path.join(here, "../firmware/src/pins.h")).read())}
skip = {"PA13", "PA14", "PB8"}                     # SWD and BOOT0 keep their reset function
bad = [(p, hw.get(p), fw.get(p)) for p in sorted(set(hw) | set(fw)) if p not in skip and hw.get(p) != fw.get(p)]
print(f"{len(fw)} firmware pins checked, {len(bad)} mismatches", bad or "")
sys.exit(bool(bad))
