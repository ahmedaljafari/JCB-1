"""
Build JCB-1.kicad_pcb from the netlist KiCad exported from the schematic (JCB-1.net):
footprints, symbol links (for schematic parity), nets on every pad, region-based
placement without courtyard overlaps, board outline, mounting holes and the
ground / power planes of the 6-layer stackup.

Run with KiCad's bundled Python:
  "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" tools/gen_pcb.py JCB-1
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew  # noqa: E402
import sexpr  # noqa: E402
import netlist as src  # noqa: E402

W, H = 120.0, 90.0
FP_DIR = sexpr.FP_DIR

# Region rectangles (x0, y0, x1, y1) in mm - see DESIGN.md floorplan
REGIONS = {
    "PWR": (8.0, 9.0, 36.0, 88.0),
    "DRV": (38.0, 2.0, 72.0, 36.0),
    "INV": (38.0, 40.0, 72.0, 80.0),
    "FT": (74.0, 9.0, 118.0, 24.0),
    "LOGIC": (74.0, 26.0, 98.0, 61.0),
    "ENC": (74.0, 62.0, 98.0, 81.5),
    "FIELD": (105.0, 26.0, 118.0, 40.0),
    "CAN": (107.5, 50.0, 116.0, 88.0),
}
# Fixed placements: ref -> (x, y, rotation)
FIXED = {
    # connectors: (x, y, rot, edge) - edge snaps the courtyard flush to that board edge
    "J1": (6.0, 21.0, 90, "L"),
    "J2": (56.5, 85.0, 180, "B"), "J4": (80.0, 85.5, 0, "B"), "J6": (91.0, 85.5, 0, "B"),
    "J5": (84.0, 3.5, 180, "T"), "J9": (104.0, 3.5, 180, "T"),
    "U12": (102.0, 30.0, 0, None), "U13": (102.0, 40.0, 0, None), "J8": (116.0, 36.0, 90, "R"),
    "U15": (102.0, 60.0, 0, None), "J3": (116.5, 66.0, 90, "R"), "J10": (116.5, 77.0, 90, "R"),
    # bulk capacitors right beside the bridge, half-bridge columns A/B/C
    "C1": (25.0, 46.0, 0, None), "C2": (25.0, 66.0, 0, None),
    "H1": (3.5, 3.5, 0, None), "H2": (W - 3.5, 3.5, 0, None), "H3": (3.5, H - 3.5, 0, None),
    "H4": (W - 3.5, H - 3.5, 0, None),
}
# Half-bridge columns (vertical stack: caps -> HS FET -> LS FET -> shunt), ordered A, B, C from the
# left in the order of U3's driver pins (A on its west side, then B and C along the south side).
# J2 carries C/B/A on pins 1/2/3, so the phase pours reach it without crossing.
PHASE_X = {"A": 41.5, "B": 53.5, "C": 65.5}
PHASE_PARTS = {"A": ("Q1", "Q2", "R1", "R11", "R12", "C7", "C8"),
               "B": ("Q3", "Q4", "R2", "R13", "R14", "C5", "C6"),
               "C": ("Q5", "Q6", "R3", "R15", "R16", "C3", "C4")}
Y_CAP, Y_HS, Y_LS, Y_SHUNT = 41.0, 47.7, 55.9, 64.0
for _ph, (_hs, _ls, _rs, _rgh, _rgl, _ca, _cb) in PHASE_PARTS.items():
    _x = PHASE_X[_ph]
    FIXED.update({_hs: (_x, Y_HS, 90, None), _ls: (_x, Y_LS, 90, None), _rs: (_x, Y_SHUNT, 270, None),
                  _rgh: (_x + 4.5, Y_HS + 2.9, 180, None), _rgl: (_x + 4.5, Y_LS + 2.9, 180, None),
                  _ca: (_x - 1.7, Y_CAP, 90, None), _cb: (_x + 1.7, Y_CAP, 90, None)})
FIXED["U3"] = (55.0, 25.0, 0, None)
# Input path in one straight chain: J1 -> TVS -> sense resistor -> pass FET -> VBUS pour -> C1/C2
FIXED.update({"D1": (14.5, 12.0, 90, None), "C10": (12.6, 24.2, 270, None),
              "RSNS1": (18.0, 21.0, 0, None), "Q7": (27.0, 21.0, 180, None), "U2": (18.75, 25.5, 0, None),
              "R4": (30.2, 16.5, 270, None),
              "R5": (10.2, 26.6, 270, None), "R6": (10.2, 29.8, 270, None),     # UVLO divider
              "R7": (8.4, 26.6, 270, None), "R8": (8.4, 29.8, 270, None),       # OVLO divider
              "C9": (23.0, 27.6, 270, None), "R9": (24.8, 27.6, 270, None), "R10": (26.6, 27.6, 270, None)})
FIXED["RT1"] = (59.5, 66.0, 90, None)
# DRV8353 buck + support parts, placed against U3's pins (north: buck, west: charge pump, east: AVDD)
FIXED.update({
    "D4": (56.1, 15.4, 90, None), "L1": (64.5, 8.6, 90, None),                      # SW node: pin 42 -> D4 -> L1
    "C14": (53.1, 15.6, 90, None), "C18": (51.2, 15.6, 90, None), "C19": (49.4, 15.6, 90, None),   # pins 43..48,
    "R17": (47.6, 15.6, 90, None), "R18": (45.8, 15.6, 90, None), "R20": (44.0, 15.6, 90, None),   # in pin order
    "R19": (42.2, 15.6, 270, None),
    "C21": (55.8, 3.0, 180, None), "C22": (55.8, 5.4, 180, None),                    # +5V output caps
    "C17": (59.6, 17.6, 180, None),                                                   # DVDD (pin 40)
    "NT1": (51.5, 10.0, 0, None), "NT2": (61.5, 23.2, 0, None),                       # PGND-GND / AGND-GND ties
    "C11": (44.6, 21.0, 180, None), "C12": (47.6, 22.2, 90, None), "C13": (45.0, 23.6, 90, None),  # pins 2..7
    "C20": (42.9, 23.6, 90, None), "C15": (40.2, 22.5, 90, None),                    # VM decoupling
    "C16": (61.6, 26.5, 90, None),                                                    # AVDD (pins 26/27)
    "R21": (66.0, 27.0, 90, None), "R22": (67.8, 27.0, 90, None), "R23": (69.6, 27.0, 90, None)})
GAP = 0.5  # courtyard-to-courtyard spacing used by the packer
# Fine-pitch ICs keep a routing ring free of other parts (mm beyond the courtyard), so their 0.5 mm-pitch
# pins have an escape corridor. Without it the packer butts U9/U10/Y1 against the MCU.
ROUTE_MARGIN = {}                          # tried {"U1": 2.0, "U9": 1.5, "U10": 1.5}: 105 routed vs 109, so unused


def mm(x, y):
    return pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))


def read_netlist(path):
    tree = sexpr.parse(open(path, encoding="utf-8").read())
    comps = {}
    for c in sexpr.find(sexpr.first(tree, "components"), "comp"):
        ref = sexpr.first(c, "ref")[1]
        comps[ref] = dict(value=sexpr.first(c, "value")[1],
                          footprint=(sexpr.first(c, "footprint") or [None, ""])[1],
                          tstamp=sexpr.first(c, "tstamps")[1])
    nets = []
    for n in sexpr.find(sexpr.first(tree, "nets"), "net"):
        name = sexpr.first(n, "name")[1]
        nodes = [(sexpr.first(x, "ref")[1], sexpr.first(x, "pin")[1]) for x in sexpr.find(n, "node")]
        nets.append((name, nodes))
    return comps, nets


def bbox_mm(fp):
    try:
        b = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
        if b.GetWidth() <= 0:
            raise ValueError
    except Exception:
        b = fp.GetBoundingBox(False)
    return (pcbnew.ToMM(b.GetX()), pcbnew.ToMM(b.GetY()),
            pcbnew.ToMM(b.GetX() + b.GetWidth()), pcbnew.ToMM(b.GetY() + b.GetHeight()))


def overlaps(r, placed):
    for p in placed:
        if not (r[2] + GAP <= p[0] or p[2] + GAP <= r[0] or r[3] + GAP <= p[1] or p[3] + GAP <= r[1]):
            return True
    return False


def inflate(r, m):
    return (r[0] - m, r[1] - m, r[2] + m, r[3] + m)


def pack(fp, region, placed, m=0.0):
    x0, y0, x1, y1 = REGIONS[region]
    fp.SetPosition(mm(0, 0))
    bx0, by0, bx1, by1 = bbox_mm(fp)
    w, h = bx1 - bx0, by1 - by0
    y = y0 + m
    while y + h <= y1:
        x = x0 + m
        while x + w <= x1:
            r = (x, y, x + w, y + h)
            if not overlaps(inflate(r, m), placed):
                fp.SetPosition(mm(x - bx0, y - by0))
                placed.append(inflate(r, m))
                return True
            x += 0.25
        y += 0.25
    return False


def add_zone(board, netname, layer, pts, nets, priority=0):
    net = nets.get(netname) or nets.get(netname.lstrip("/"))
    if net is None:
        raise KeyError("zone net not found: " + netname)
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    if net:
        z.SetNet(net)
    z.SetAssignedPriority(priority) if hasattr(z, "SetAssignedPriority") else None
    ol = z.Outline()
    ol.NewOutline()
    for x, y in pts:
        ol.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
    z.SetLocalClearance(pcbnew.FromMM(0.3))
    z.SetMinThickness(pcbnew.FromMM(0.2))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    board.Add(z)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def main(projdir):
    comps, nets_list = read_netlist(os.path.join(projdir, "JCB-1.net"))
    region_of = {c["ref"]: c["region"] for c in src.COMPONENTS}
    mpn_of = {c["ref"]: c["mpn"] for c in src.COMPONENTS}
    board = pcbnew.NewBoard(os.path.join(projdir, "JCB-1.kicad_pcb"))
    board.SetCopperLayerCount(6)

    outline = pcbnew.PCB_SHAPE(board)
    outline.SetShape(pcbnew.SHAPE_T_RECT)
    outline.SetStart(mm(0, 0))
    outline.SetEnd(mm(W, H))
    outline.SetLayer(pcbnew.Edge_Cuts)
    outline.SetWidth(pcbnew.FromMM(0.1))
    board.Add(outline)

    nets = {}
    for name, _ in nets_list:
        ni = pcbnew.NETINFO_ITEM(board, name)
        board.Add(ni)
        nets[name] = ni

    fps, placed, failed = {}, [], []
    # fixed parts first, then regions in a stable order (large parts first)
    order = sorted(comps, key=lambda r: (r not in FIXED, region_of.get(r, "")))
    loaded = {}
    for ref in order:
        c = comps[ref]
        lib, name = c["footprint"].split(":", 1)
        fp = pcbnew.FootprintLoad(os.path.join(FP_DIR, lib + ".pretty"), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(c["value"])
        mpn = mpn_of.get(ref, "")
        fp.SetField("MPN", mpn)
        for fld in fp.GetFields():
            if fld.GetName() == "MPN":
                fld.SetVisible(False)
                fld.SetLayer(pcbnew.F_Fab)
        fp.SetPath(pcbnew.KIID_PATH("/" + c["tstamp"]))
        for setter, val in (("SetSheetname", "/"), ("SetSheetfile", "JCB-1.kicad_sch")):
            if hasattr(fp, setter):
                getattr(fp, setter)(val)
        board.Add(fp)
        loaded[ref] = fp
    for ref in [r for r in order if r in FIXED]:
        x, y, rot, edge = FIXED[ref]
        fp = loaded[ref]
        fp.SetOrientationDegrees(rot)
        fp.SetPosition(mm(x, y))
        if edge:
            b = bbox_mm(fp)
            dx = {"L": -b[0], "R": W - b[2]}.get(edge, 0.0)
            dy = {"T": -b[1], "B": H - b[3]}.get(edge, 0.0)
            fp.SetPosition(mm(x + dx, y + dy))
        placed.append(inflate(bbox_mm(fp), ROUTE_MARGIN.get(ref, 0.0)))
    movable = [r for r in order if r not in FIXED]
    movable.sort(key=lambda r: -((lambda b: (b[2] - b[0]) * (b[3] - b[1]))(bbox_mm(loaded[r]))))
    for ref in movable:
        region = region_of.get(ref, "LOGIC")
        region = {"ISO_STO_A": "FIELD", "ISO_STO_B": "FIELD", "ISO_CAN": "CAN", "HOLE": "PWR"}.get(region, region)
        m = ROUTE_MARGIN.get(ref, 0.0)
        if not pack(loaded[ref], region, placed, m):
            fallback = {"ENC": "LOGIC", "LOGIC": "ENC", "FT": "LOGIC", "DRV": "INV", "INV": "DRV"}.get(region)
            if not (fallback and pack(loaded[ref], fallback, placed, m)):
                failed.append((ref, region))

    for name, nodes in nets_list:
        for ref, pin in nodes:
            fp = loaded.get(ref)
            if not fp:
                continue
            for pad in fp.Pads():
                if pad.GetNumber() == pin:
                    pad.SetNet(nets[name])

    # ---- planes (L2 = In1.Cu, L5 = In4.Cu grounds; L4 = In3.Cu VBUS) ----
    e = 0.5
    for layer in (pcbnew.In1_Cu, pcbnew.In4_Cu):
        add_zone(board, "/PGND", layer, rect(e, e, 73.0, H - e), nets)
        add_zone(board, "/AGND", layer, rect(73.6, e, W - e, 25.0), nets)
        add_zone(board, "/GND", layer, [(73.6, 25.6), (100.0, 25.6), (100.0, 47.5), (98.2, 47.5),
                                        (98.2, H - e), (73.6, H - e)], nets)
        add_zone(board, "/GND_FIELD", layer, rect(104.0, 25.6, W - e, 46.0), nets)
        add_zone(board, "/GND_ISO", layer, rect(106.2, 50.0, W - e, H - e), nets)
    add_zone(board, "/VBUS", pcbnew.In3_Cu, rect(e, e, 73.0, H - e), nets)
    add_zone(board, "/+3V3D", pcbnew.In3_Cu, [(73.6, 25.6), (100.0, 25.6), (100.0, 47.5), (98.2, 47.5),
                                              (98.2, H - e), (73.6, H - e)], nets)
    add_zone(board, "/+3V3A", pcbnew.In3_Cu, rect(73.6, e, W - e, 25.0), nets)

    # copper keep-out rings around the mounting holes (all layers)
    for i in range(1, 5):
        x, y = FIXED[f"H{i}"][:2]
        ko = pcbnew.ZONE(board)
        ko.SetIsRuleArea(True)
        ko.SetDoNotAllowZoneFills(True) if hasattr(ko, "SetDoNotAllowZoneFills") else ko.SetDoNotAllowCopperPour(True)
        ko.SetDoNotAllowTracks(True)
        ko.SetDoNotAllowVias(True)
        ko.SetDoNotAllowPads(False)
        ko.SetDoNotAllowFootprints(False)
        ko.SetLayerSet(pcbnew.LSET.AllCuMask())
        ol = ko.Outline()
        ol.NewOutline()
        for k in range(24):
            a = 2 * 3.14159265 * k / 24
            ol.Append(pcbnew.FromMM(x + 3.4 * __import__("math").cos(a)), pcbnew.FromMM(y + 3.4 * __import__("math").sin(a)))
        board.Add(ko)

    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    board.Save(os.path.join(projdir, "JCB-1.kicad_pcb"))
    print(f"footprints: {len(loaded)}  nets: {len(nets)}  zones: {len(board.Zones())}")
    for ref, region in failed:
        print(f"  could not place {ref} in region {region}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ".")
