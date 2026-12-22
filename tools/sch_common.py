"""
Generate JCB-1.kicad_sch (+ JCB.kicad_sym, sym-lib-table) from netlist.py.

Every connected pin gets a short wire stub and a net label; unconnected pins get a
no-connect flag. Symbols are grouped by functional block with a title per block.
Usage:  python gen_sch.py <output_dir>
"""
import json
import math
import os
import sys
import uuid

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sexpr  # noqa: E402
from sexpr import Sym, dump, find, first, get_symbol, symbol_pins  # noqa: E402
import netlist  # noqa: E402

GRID = 2.54
NO_BOM = {"H1", "H2", "H3", "H4", "H5", "H6", "J7", "JP1", "NT1", "NT2"}  # their footprints are excluded from BOM
STUB = 2.54
FONT = [Sym("font"), [Sym("size"), 1.27, 1.27]]
PROJECT = "JCB-1"
ROOT_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "jcb-1-root"))


def uid(*key):
    return str(uuid.uuid5(uuid.NAMESPACE_URL, "jcb-1/" + "/".join(map(str, key))))


def snap(v):
    return round(v / GRID) * GRID


# ---------------------------------------------------------------- custom symbols
CUSTOM = {
    "DRV8353RS": dict(
        fp="Package_DFN_QFN:Texas_RGZ0048A_VQFN-48-1EP_7x7mm_P0.5mm_EP5.15x5.15mm_ThermalVias",
        ds="https://www.ti.com/lit/ds/symlink/drv8353.pdf",
        left=[("5", "VM", "power_in"), ("6", "VDRAIN", "input"), ("43", "VIN", "power_in"), None,
              ("34", "INHA", "input"), ("35", "INLA", "input"), ("36", "INHB", "input"), ("37", "INLB", "input"),
              ("38", "INHC", "input"), ("39", "INLC", "input"), None,
              ("33", "ENABLE", "input"), ("28", "nFAULT", "open_collector"), None,
              ("32", "nSCS", "input"), ("31", "SCLK", "input"), ("30", "SDI", "input"),
              ("29", "SDO", "open_collector"), None,
              ("26", "VREF", "power_in"), ("40", "DVDD", "power_out"), None,
              ("47", "RT/SD", "input"), ("46", "RCL", "input"), ("48", "FB", "input"),
              ("44", "VCC", "power_out"), ("45", "BST", "passive"), ("42", "SW", "output"), None,
              ("1", "GND", "power_in"), ("27", "AGND", "power_in"), ("41", "DGND", "power_in"),
              ("49", "PAD", "power_in")],
        right=[("7", "VCP", "power_out"), ("4", "CPH", "passive"), ("3", "CPL", "passive"),
               ("2", "VGLS", "power_out"), None,
               ("8", "GHA", "output"), ("9", "SHA", "input"), ("10", "GLA", "output"), ("11", "SPA", "input"),
               ("12", "SNA", "input"), ("25", "SOA", "output"), None,
               ("17", "GHB", "output"), ("16", "SHB", "input"), ("15", "GLB", "output"), ("14", "SPB", "input"),
               ("13", "SNB", "input"), ("24", "SOB", "output"), None,
               ("18", "GHC", "output"), ("19", "SHC", "input"), ("20", "GLC", "output"), ("21", "SPC", "input"),
               ("22", "SNC", "input"), ("23", "SOC", "output")]),
    "AS5047P": dict(
        fp="Package_SO:TSSOP-14_4.4x5mm_P0.65mm",
        ds="https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5047p-high-resolution-position-sensor",
        left=[("11", "VDD", "power_in"), ("12", "VDD3V3", "power_in"), None,
              ("1", "CSn", "input"), ("2", "CLK", "input"), ("3", "MISO", "output"), ("4", "MOSI", "input"),
              None, ("5", "TEST", "input"), ("13", "GND", "power_in")],
        right=[("7", "A", "output"), ("6", "B", "output"), ("14", "I/PWM", "output"), None,
               ("10", "U", "output"), ("9", "V", "output"), ("8", "W/PWM", "output")]),
    "TPS3431": dict(
        fp="Package_DFN_QFN:Texas_DRB0008A",
        ds="https://www.ti.com/lit/ds/symlink/tps3431.pdf",
        left=[("1", "VDD", "power_in"), ("3", "EN", "input"), ("6", "WDI", "input"), ("5", "SET1", "input"),
              ("2", "CWD", "passive"), None, ("4", "GND", "power_in"), ("9", "PAD", "power_in")],
        right=[("7", "WDO", "open_collector"), ("8", "ENOUT", "open_collector")]),
}


def make_custom(name):
    d = CUSTOM[name]
    width = max(len(p[1]) for p in d["left"] + d["right"] if p) * 1.27 * 2 + 5.08
    width = snap(width / 2) * 2
    rows = max(len(d["left"]), len(d["right"]))
    top = snap((rows - 1) * GRID / 2)
    props = [[Sym("property"), k, v, [Sym("at"), 0, 0, 0], [Sym("effects"), FONT] + ([[Sym("hide"), Sym("yes")]] if hide else [])]
             for k, v, hide in (("Reference", "U", False), ("Value", name, False), ("Footprint", d["fp"], True),
                                ("Datasheet", d["ds"], True), ("Description", f"{name} (JCB-1 custom symbol)", True))]
    props[0][3] = [Sym("at"), 0, top + 3.81, 0]
    props[1][3] = [Sym("at"), 0, -top - 3.81, 0]
    body = [Sym("symbol"), f"{name}_0_1",
            [Sym("rectangle"), [Sym("start"), -width / 2, top + GRID], [Sym("end"), width / 2, -top - GRID],
             [Sym("stroke"), [Sym("width"), 0.254], [Sym("type"), Sym("default")]],
             [Sym("fill"), [Sym("type"), Sym("background")]]]]
    pins = [Sym("symbol"), f"{name}_1_1"]
    for side, plist in (("L", d["left"]), ("R", d["right"])):
        for i, p in enumerate(plist):
            if not p:
                continue
            num, pname, ptype = p
            x = -width / 2 - GRID if side == "L" else width / 2 + GRID
            ang = 0 if side == "L" else 180
            pins.append([Sym("pin"), Sym(ptype), Sym("line"), [Sym("at"), x, top - i * GRID, ang],
                         [Sym("length"), GRID], [Sym("name"), pname, [Sym("effects"), FONT]],
                         [Sym("number"), num, [Sym("effects"), FONT]]])
    return [Sym("symbol"), name, [Sym("pin_names"), [Sym("offset"), 1.016]],
            [Sym("exclude_from_sim"), Sym("no")], [Sym("in_bom"), Sym("yes")], [Sym("on_board"), Sym("yes")]] + props + [body, pins]


def resolve_symbol(lib_id):
    lib, name = lib_id.split(":", 1)
    if lib == "JCB":
        s = make_custom(name)
        s = [s[0], lib_id] + s[2:]
        return s
    return get_symbol(lib_id)


# ---------------------------------------------------------------- placement
REGION_ORDER = [("PWR", "POWER ENTRY  -  hot-swap, TVS, bulk (PGND)"),
                ("DRV", "GATE DRIVER DRV8353RS + 5 V BUCK"),
                ("INV", "3-PHASE INVERTER + SHUNTS (PGND)"),
                ("LOGIC", "MCU STM32G474, LDOs, SWD, SAFETY LOGIC, SENSE FILTERS (GND / AGND)"),
                ("ISO_STO_A", "STO CHANNEL A (isolated, IEC 61131-2 input)"),
                ("ISO_STO_B", "STO CHANNEL B (isolated)"),
                ("FIELD", "STO FIELD SIDE (GND_FIELD)"),
                ("ENC", "ENCODERS (AS5047P + BiSS-C RS-485) + HOLDING BRAKE"),
                ("FT", "6-AXIS F/T BRIDGE ACQUISITION (AGND)"),
                ("ISO_CAN", "ISOLATED CAN-FD (5 kVrms)"),
                ("CAN", "CAN BUS SIDE (GND_ISO)"),
                ("HOLE", "MECHANICAL")]


def label_len(name):
    return len(name) * 1.0 + 1.5


def pin_geometry(pins):
    """Return per-pin endpoint (schematic coords rel. to origin) and outward unit vector."""
    out = []
    for p in pins:
        a = math.radians(p["angle"] + 180)
        dx, dy = round(math.cos(a)), -round(math.sin(a))
        out.append((p, p["x"], -p["y"], dx, dy))
    return out


def extents(pins, conns):
    xs, ys = [-5.08, 5.08], [-5.08, 5.08]
    for p, x, y, dx, dy in pin_geometry(pins):
        xs.append(x)
        ys.append(y)
        net = conns.get(p["number"])
        if net:
            reach = STUB + label_len(net)
            xs.append(x + dx * reach)
            ys.append(y + dy * reach)
    return min(xs), max(xs), min(ys) - 5, max(ys) + 5


def map_conns(comp, pins):
    by_num = {}
    names = {}
    for p in pins:
        names.setdefault(p["name"], []).append(p["number"])
    for key, net in comp["conns"].items():
        if key in names and not any(p["number"] == key for p in pins):
            for n in names[key]:
                by_num[n] = net
        elif any(p["number"] == key for p in pins):
            by_num[key] = net
        elif key in names:
            for n in names[key]:
                by_num[n] = net
        else:
            raise KeyError(f"{comp['ref']}: pin '{key}' not found in {comp['lib_id']}")
    return by_num


def main(outdir):
    os.makedirs(outdir, exist_ok=True)
    lib_syms, items, uuids = {}, [], {}
    comps = list(netlist.COMPONENTS)
    # PWR_FLAG pseudo-components
    for i, net in enumerate(netlist.PWR_FLAGS, 1):
        comps.append(dict(ref=f"#FLG{i:02d}", lib_id="power:PWR_FLAG", value="PWR_FLAG", footprint="",
                          region="FLAGS", conns={"1": net}, mpn="", dnp=False))
    regions = REGION_ORDER + [("FLAGS", "POWER FLAGS (ERC)")]

    prepared = []
    for c in comps:
        if c["lib_id"] not in lib_syms:
            lib_syms[c["lib_id"]] = resolve_symbol(c["lib_id"])
        pins = symbol_pins(lib_syms[c["lib_id"]])
        conns = map_conns(c, pins)
        prepared.append((c, pins, conns, extents(pins, conns)))

    col_w = 560.0
    col_y = [30.0, 30.0]
    for region, title in regions:
        group = [t for t in prepared if t[0]["region"] == region]
        if not group:
            continue
        col = 0 if col_y[0] <= col_y[1] else 1
        x0, y = 20.0 + col * (col_w + 20), col_y[col]
        page_w = x0 + col_w
        items.append([Sym("text"), title, [Sym("exclude_from_sim"), Sym("no")], [Sym("at"), snap(x0), snap(y), 0],
                      [Sym("effects"), [Sym("font"), [Sym("size"), 3, 3], [Sym("thickness"), 0.6], [Sym("bold"), Sym("yes")]],
                       [Sym("justify"), Sym("left"), Sym("bottom")]], [Sym("uuid"), uid("title", region)]])
        y += 8
        x, row_h = x0, 0.0
        for c, pins, conns, (mnx, mxx, mny, mxy) in group:
            w, h = mxx - mnx + 6, mxy - mny + 2
            if x + w > page_w and x > x0:
                x, y, row_h = x0, y + row_h + 4, 0.0
            sx, sy = snap(x - mnx), snap(y - mny)
            place_symbol(items, c, pins, conns, sx, sy, mny, mxy, uuids)
            x += w
            row_h = max(row_h, h)
        y += row_h + 14
        col_y[col] = y

    page_w = 2 * col_w + 40
    page_h = max(594.0, max(col_y) + 20)
    sch = [Sym("kicad_sch"), [Sym("version"), 20231120], [Sym("generator"), "eeschema"],
           [Sym("generator_version"), "8.0"], [Sym("uuid"), ROOT_UUID],
           [Sym("paper"), "User", page_w, snap(page_h)],
           [Sym("title_block"), [Sym("title"), "JCB-1  1-Axis Robotic Joint Controller"], [Sym("date"), "2026-12-19"],
            [Sym("rev"), "A"], [Sym("comment"), 1, "Academic prototype - architecture inspired by da Vinci 5 (public info only)"],
            [Sym("comment"), 2, "Generated from tools/netlist.py - not for clinical use"]],
           [Sym("lib_symbols")] + list(lib_syms.values())]
    sch += items
    sch.append([Sym("sheet_instances"), [Sym("path"), "/", [Sym("page"), "1"]]])
    with open(os.path.join(outdir, PROJECT + ".kicad_sch"), "w", encoding="utf-8") as f:
        f.write(dump(sch) + "\n")

    # custom symbol library + table
    lib = [Sym("kicad_symbol_lib"), [Sym("version"), 20231120], [Sym("generator"), "jcb_gen"]]
    lib += [make_custom(n) for n in CUSTOM]
    with open(os.path.join(outdir, "JCB.kicad_sym"), "w", encoding="utf-8") as f:
        f.write(dump(lib) + "\n")
    with open(os.path.join(outdir, "sym-lib-table"), "w", encoding="utf-8") as f:
        f.write('(sym_lib_table\n  (version 7)\n  (lib (name "JCB")(type "KiCad")(uri "${KIPRJMOD}/JCB.kicad_sym")(options "")(descr "JCB-1 custom symbols"))\n)\n')
    with open(os.path.join(outdir, "symbol_uuids.json"), "w") as f:
        json.dump(uuids, f, indent=1)
    print(f"schematic: {len(prepared)} symbols, page {page_w:.0f} x {page_h:.0f} mm")


def place_symbol(items, c, pins, conns, sx, sy, mny, mxy, uuids):
    ref = c["ref"]
    su = uid("sym", ref)
    uuids[ref] = su
    is_flag = ref.startswith("#")
    props = []
    for k, v, at, hide in (("Reference", ref, (sx, sy + mny + 2.5), False),
                           ("Value", c["value"], (sx, sy + mxy - 2.5), False),
                           ("Footprint", c["footprint"], (sx, sy), True),
                           ("Datasheet", "", (sx, sy), True),
                           ("MPN", c["mpn"], (sx, sy), True)):
        if is_flag and k == "Reference":
            hide = True
        props.append([Sym("property"), k, v, [Sym("at"), snap(at[0]) if k != "Reference" else at[0], at[1], 0],
                      [Sym("effects"), FONT] + ([[Sym("hide"), Sym("yes")]] if hide else [])])
    sym = [Sym("symbol"), [Sym("lib_id"), c["lib_id"]], [Sym("at"), sx, sy, 0], [Sym("unit"), 1],
           [Sym("exclude_from_sim"), Sym("no")], [Sym("in_bom"), Sym("no" if is_flag or ref in NO_BOM else "yes")],
           [Sym("on_board"), Sym("no" if is_flag else "yes")], [Sym("dnp"), Sym("yes" if c["dnp"] else "no")],
           [Sym("uuid"), su]] + props
    for p in pins:
        sym.append([Sym("pin"), p["number"], [Sym("uuid"), uid("pin", ref, p["number"])]])
    sym.append([Sym("instances"), [Sym("project"), PROJECT,
                                   [Sym("path"), "/" + ROOT_UUID, [Sym("reference"), ref], [Sym("unit"), 1]]]])
    items.append(sym)

    used = {}
    for p, x, y, dx, dy in pin_geometry(pins):
        ex, ey = round(sx + x, 4), round(sy + y, 4)
        net = conns.get(p["number"])
        key = (ex, ey)
        if net is None:
            if key not in used and p["type"] != "no_connect":
                used.setdefault(key, None)
            continue
        if used.get(key) == net:
            continue
        used[key] = net
        lx, ly = round(ex + dx * STUB, 4), round(ey + dy * STUB, 4)
        items.append([Sym("wire"), [Sym("pts"), [Sym("xy"), ex, ey], [Sym("xy"), lx, ly]],
                      [Sym("stroke"), [Sym("width"), 0], [Sym("type"), Sym("default")]],
                      [Sym("uuid"), uid("w", ref, p["number"])]])
        ang = {(1, 0): 0, (-1, 0): 180, (0, -1): 90, (0, 1): 270}[(dx, dy)]
        just = [Sym("justify"), Sym("left" if ang in (0, 90) else "right"), Sym("bottom")]
        items.append([Sym("label"), net, [Sym("at"), lx, ly, ang],
                      [Sym("effects"), FONT, just], [Sym("uuid"), uid("l", ref, p["number"])]])
    # no-connects for pins nobody connected at that point
    for p, x, y, dx, dy in pin_geometry(pins):
        ex, ey = round(sx + x, 4), round(sy + y, 4)
        if conns.get(p["number"]) is None and used.get((ex, ey)) is None and p["type"] != "no_connect":
            items.append([Sym("no_connect"), [Sym("at"), ex, ey], [Sym("uuid"), uid("nc", ref, p["number"])]])
            used[(ex, ey)] = "NC"


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ".")
