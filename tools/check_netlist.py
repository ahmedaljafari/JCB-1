"""Compare the netlist KiCad extracts from the schematic with tools/netlist.py, pin by pin.
Usage: python check_netlist.py JCB-1/JCB-1.net"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import netlist  # noqa: E402
import sexpr  # noqa: E402
from sch_common import map_conns, resolve_symbol  # noqa: E402

tree = sexpr.parse(open(sys.argv[1], encoding="utf-8").read())
actual = {}
for n in sexpr.find(sexpr.first(tree, "nets"), "net"):
    name = sexpr.first(n, "name")[1]
    for node in sexpr.find(n, "node"):
        actual[(sexpr.first(node, "ref")[1], sexpr.first(node, "pin")[1])] = name

errors = 0
intended_by_actual = {}
for c in netlist.COMPONENTS:
    pins = sexpr.symbol_pins(resolve_symbol(c["lib_id"]))
    want = map_conns(c, pins)
    for p in pins:
        key = (c["ref"], p["number"])
        got = actual.get(key)
        w = want.get(p["number"])
        if w is None:
            if got and not got.startswith("unconnected-"):
                print("EXTRA connection", key, got)
                errors += 1
            continue
        if got is None or got.lstrip("/") != w:
            print("MISMATCH", key, "want", w, "got", got)
            errors += 1
        intended_by_actual.setdefault(got, set()).add(w)
for net, ws in intended_by_actual.items():
    if len(ws) > 1:
        print("SHORT: schematic net", net, "joins", sorted(ws))
        errors += 1
print(f"checked {len(actual)} pins: {errors} errors")
sys.exit(1 if errors else 0)
