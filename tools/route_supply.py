"""Route the supplies of JCB-1 (run with KiCad's Python, after route_input.py):

  * DRV8353 integrated buck: pin 42 (SW) -> D4 / L1 -> +5V, with its VCC, BST, RT, RCL and FB parts
  * DRV8353 support pins: VGLS, charge pump (CPH/CPL, VCP), VM (pins 5/6), DVDD, AVDD (+3V3A), the
    PGND-GND and AGND-GND net ties, and the local GND / AGND / +3V3A islands to their planes
  * +5V from the buck to the two LDOs and the other 5 V loads, +5V_A, +5V_ENC, VISO, VISO_RAW, GND_ISO_RAW
  * every pad of a plane net (GND, AGND, +3V3D, +3V3A, GND_ISO, GND_FIELD, PGND, VBUS) into its plane,
    with a via only where that plane is the pad's own net (the planes are split by region)
Usage: python route_supply.py <project dir>
"""
import math
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from route_power import (BOT, F, GRID, IN2, PVIA_D, PVIA_DRILL, Board, Router, cells_in,  # noqa: E402
                         dist, fine_w, net_class)

BOARD = (1.0, 1.0, 119.0, 89.0)
WIDE = {"+5V": 0.4, "+5V_A": 0.4, "+5V_ENC": 0.4, "VISO": 0.4, "VISO_RAW": 0.4, "GND_ISO_RAW": 0.4,
        "GND": 0.4, "AGND": 0.4, "+3V3D": 0.3, "+3V3A": 0.3, "BUCK_SW": 0.4}
DRV_REFS = {"U3", "D4", "L1", "C11", "C12", "C13", "C14", "C15", "C16", "C17", "C18", "C19", "C20", "C21", "C22",
            "R17", "R18", "R19", "R20", "R21", "R22", "R23", "NT1", "NT2"}
ISOLATORS = {"U12", "U13", "U15"}
BRAKE_REFS = {"D3", "J6", "Q8"}          # brake coil current: 0.45 mm (POWER tracks must stay < 0.5 mm)


class SupplyRouter(Router):
    BOX = BOARD

    def __init__(self, B):
        super().__init__(B)
        self.wide = False

    def width(self, net, x, y):
        n = net.lstrip("/")
        if self.B.in_u3(x, y, 2.3) or any(b[0] - 1 <= x <= b[2] + 1 and b[1] - 1 <= y <= b[3] + 1 for b in self.B.fine):
            return fine_w(net)
        if net_class(net) == "POWER":
            return 0.45 if self.wide else 0.2
        return WIDE.get(n, 0.25)


def pad_box(B, ref, num=None):
    bb = (ref if num is None else B.pad(ref, num)).GetBoundingBox()
    return (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()))


def grow(r, m):
    return (max(BOARD[0], r[0] - m), max(BOARD[1], r[1] - m), min(BOARD[2], r[2] + m), min(BOARD[3], r[3] + m))


def union(a, b):
    return (min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3]))


def prepare(B):
    """Obstacles and fine-pitch boxes shared with route_signals.py."""
    for f in B.b.GetFootprints():                   # the copper bridge of each net tie blocks other nets
        if not f.GetReference().startswith("NT"):
            continue
        pb = sorted(pad_box(B, f.GetReference(), p.GetNumber()) for p in f.Pads())
        y0, y1 = min(b[1] for b in pb), max(b[3] for b in pb)
        B.add_obs(("rect", (pb[0][2], y0, pb[-1][0], y1)), F, "<tie>", "shape", f.GetReference())
        B.add_obs(("rect", (pb[0][0], y0, pb[-1][2], y1)), F, "<tie>", "tievia", f.GetReference())   # hole clearance
    for f in B.b.GetFootprints():
        if f.GetReference().startswith("U") and f.GetReference() not in ("U2", "U3"):
            c = f.GetCourtyard(pcbnew.F_CrtYd).BBox()
            B.fine.append((pcbnew.ToMM(c.GetX()), pcbnew.ToMM(c.GetY()), pcbnew.ToMM(c.GetRight()), pcbnew.ToMM(c.GetBottom())))


def main(projdir):
    pcb_path = os.path.join(projdir, "JCB-1.kicad_pcb")
    B = Board(pcb_path)
    B.load_existing()
    prepare(B)
    R = SupplyRouter(B)

    # plane regions per net, from the inner-layer zones
    planes = {}
    for z in B.b.Zones():
        if z.GetIsRuleArea() or z.GetLayer() in (F, BOT, IN2):
            continue
        bb = z.GetBoundingBox()
        r = (pcbnew.ToMM(bb.GetX()) + 0.8, pcbnew.ToMM(bb.GetY()) + 0.8, pcbnew.ToMM(bb.GetRight()) - 0.8,
             pcbnew.ToMM(bb.GetBottom()) - 0.8)
        planes.setdefault(z.GetNetname().lstrip("/"), set()).add(r)

    def in_plane(net, x, y):
        return any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in planes.get(net.lstrip("/"), ()))

    done, failed = [0], []

    def go(net, start, goal=None, box=None, plane=False, wide=False, end=None, goal_layer=F):
        """start: (ref, pad). goal: (ref, pad), a rect, a list of rects (cells on F), or None with plane=True."""
        if isinstance(start, tuple):
            sx, sy = B.padxy(*start)
            sb = pad_box(B, *start)
        else:                                   # a pad object
            sx, sy = pcbnew.ToMM(start.GetPosition().x), pcbnew.ToMM(start.GetPosition().y)
            sb = pad_box(B, start)
        R.wide = wide
        if plane:
            regions = planes.get(net.lstrip("/"), ())
            if not regions:
                failed.append((net, start, "no plane"))
                return False
            near = min(regions, key=lambda r: math.hypot(max(r[0] - sx, 0, sx - r[2]), max(r[1] - sy, 0, sy - r[3])))
            R.BOX = box or grow(union(sb, (min(max(sx, near[0]), near[2]), min(max(sy, near[1]), near[3])) * 2), 8.0)
            keep = grow(sb, 0.45)
            vg = lambda x, y: in_plane(net, x, y) and not (keep[0] <= x <= keep[2] and keep[1] <= y <= keep[3])
            path = R.route(net, start, set(), F, [R.BOX], via_goal=vg, hint=near)
            if path is None:
                failed.append((net, start))
                return False
            # isolator pads (U12/U13/U15): start inside the pad's outer end, not at its centre
            R.commit(net, path, None if isinstance(start, tuple) and start[0] in ISOLATORS else (sx, sy))
            x, y = path[-1][0][0] * GRID, path[-1][0][1] * GRID
            v = B.via(x, y, net)
            if v != (x, y):
                B.track([(x, y), v], 0.25, net, path[-1][1])
        else:
            if isinstance(goal, tuple) and isinstance(goal[0], str):
                rects = [pad_box(B, *goal)]
                end = end or B.padxy(*goal)
            elif isinstance(goal, tuple):
                rects = [goal]
            else:
                rects = goal
            cells = set()
            for r in rects:
                cells |= cells_in(*r)
            gb = rects[0]
            for r in rects[1:]:
                gb = union(gb, r)
            R.BOX = box or grow(union(sb, gb), 4.0)
            path = R.route(net, start, cells, goal_layer, [R.BOX])
            if path is None:
                failed.append((net, start))
                return False
            R.commit(net, path, None if isinstance(start, tuple) and start[0] in ISOLATORS else (sx, sy), end)
        done[0] += 1
        return True

    def pour(net, pts, rects):
        B.zone(net, F, pts, 1)
        for r in rects:                    # obstacle = the pour's rectangles, not its bounding box
            B.add_obs(("rect", r), F, net, "pour")

    rect = lambda r: [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]
    up = lambda ref, n: (B.padxy(ref, n)[0], pad_box(B, ref, n)[3])     # bottom edge of a pad, at its x

    # ================================================================ buck (U3 north side)
    sw = [(55.2, 18.65), (57.0, 18.65), (57.0, 16.15), (67.2, 16.15), (67.2, 12.0), (61.8, 12.0), (61.8, 15.25), (55.2, 15.25)]
    pour("BUCK_SW", sw, [(55.2, 15.25, 57.0, 18.65), (55.2, 15.25, 67.2, 16.15), (61.8, 12.0, 67.2, 16.15)])                                            # D4 cathode -> L1 pin 1
    pgnd = [(48.3, 8.8), (50.7, 8.8), (50.7, 11.6), (57.4, 11.6), (57.4, 14.4), (50.5, 14.4), (50.5, 12.0), (48.3, 12.0)]
    pour("PGND", pgnd, [(48.3, 8.8, 50.7, 12.0), (50.5, 11.6, 57.4, 14.4)])                                             # D4 anode + C14/C18 returns + NT1
    pour("+5V", rect((56.2, 1.6, 67.2, 6.3)), [(56.2, 1.6, 67.2, 6.3)])                       # L1 pin 2 -> C21/C22
    for x, y in ((49.5, 11.55), (51.0, 12.2), (52.3, 12.2), (53.6, 12.2)):
        B.via(x, y, "PGND", PVIA_D, PVIA_DRILL)
    # SW: pin 42 straight into D4's cathode
    B.track([B.padxy("U3", 42), (55.25, 19.0), (55.6, 18.65)], 0.25, "BUCK_SW")
    # nested escape of pins 43..48 to the part row above them (rightmost pin turns highest)
    for pin, ref, level in ((43, "C14", 17.5), (44, "C18", 17.95), (45, "C19", 18.4),
                            (46, "R17", 18.85), (47, "R18", 19.3), (48, "R20", 19.75)):
        net = B.pad("U3", pin).GetNetname()
        px, py = B.padxy("U3", pin)
        tx, ty = up(ref, 1)
        B.track([(px, py), (px, level), (tx, level), (tx, ty - 0.2)], 0.2 if pin == 43 else 0.25, net)
    # pins 41 (GND) and 40 (DVDD) under D4: out to the right, to C17
    for pin, padn, level in ((41, 2, 19.15), (40, 1, 19.6)):
        net = B.pad("U3", pin).GetNetname()
        px, py = B.padxy("U3", pin)
        tx, ty = up("C17", padn)
        B.track([(px, py), (px, level), (tx, level), (tx, ty - 0.2)], 0.25, net)
    # pin 1 (PGND) into the exposed pad; pins 5 and 6 (VBUS) joined
    p1 = B.padxy("U3", 1)
    B.track([p1, (p1[0] + 0.45, p1[1]), (52.6, 22.6)], 0.25, "PGND")
    B.track([B.padxy("U3", 5), B.padxy("U3", 6)], 0.2, "VBUS")

    # ---------------------------------------------------------------- routed, DRV area
    go("BUCK_SW", ("C19", 2), (55.2, 15.25, 57.0, 18.65))
    go("BUCK_FB", ("R19", 2), ("R20", 1))
    go("+5V", ("R19", 1), (56.2, 1.6, 67.2, 6.3))
    # west side, top pin first
    go("VGLS", ("U3", 2), ("C11", 1))
    go("CPL", ("U3", 3), ("C12", 2))
    go("CPH", ("U3", 4), ("C12", 1))
    go("VCP", ("U3", 7), ("C13", 1))
    go("VBUS", ("U3", 5), plane=True)
    # east side
    go("+3V3A", ("U3", 26), ("C16", 1))
    go("AGND", ("U3", 27), ("C16", 2))
    go("AGND", ("NT2", 1), ("C16", 2))
    go("GND", ("NT2", 2), ("C17", 2))
    go("GND", ("NT1", 2), ("C17", 2))
    go("GND", ("R23", 2), ("C17", 2))
    # plane vias of the DRV parts
    for ref, n in (("C14", 1), ("C14", 2), ("C18", 2), ("R17", 2), ("R20", 2), ("C11", 2), ("C21", 2), ("C22", 2),
                   ("C15", 2), ("C20", 2), ("R18", 2), ("C13", 2), ("C15", 1), ("C20", 1)):
        go(B.pad(ref, n).GetNetname(), (ref, n), plane=True)
    # local islands -> their own planes (the inner planes under U3 are PGND / VBUS)
    go("GND", ("NT1", 2), plane=True)
    go("AGND", ("C16", 2), plane=True)
    go("+3V3A", ("C16", 1), plane=True)
    for ref in ("R21", "R22"):
        go("+3V3D", (ref, 2), plane=True)

    def dogbone(net, ref, n):
        """Fine-pitch pad off the routing grid: straight out along the pin to an off-grid via."""
        pb = pad_box(B, ref, n)
        cx, cy = B.padxy(ref, n)
        fx, fy = (pcbnew.ToMM(v) for v in (B.fp[ref].GetPosition().x, B.fp[ref].GetPosition().y))
        horiz = (pb[2] - pb[0]) > (pb[3] - pb[1])
        d = (1 if cx > fx else -1, 0) if horiz else (0, 1 if cy > fy else -1)
        half = ((pb[2] - pb[0]) if horiz else (pb[3] - pb[1])) / 2
        w = fine_w(net)
        for k in range(8):
            L = half + 0.55 + 0.25 * k
            vx, vy = cx + d[0] * L, cy + d[1] * L
            pts = [(cx + d[0] * t, cy + d[1] * t) for t in (half, half + 0.25, L - 0.3)]
            if os.environ.get("ROUTE_DEBUG"):
                print("  dogbone", ref, n, (round(vx, 2), round(vy, 2)), in_plane(net, vx, vy),
                      [B.clear(vx, vy, LL, net, "via", 0.3) for LL in (F, IN2, BOT)], [B.clear(x, y, F, net, "track", w / 2) for x, y in pts])
                x, y = pts[0]
                print("   ", [(o[4], o[1], o[3], round(dist(o[0], x, y), 3)) for o in B.obs.get((F, int(x // 2), int(y // 2)), ()) if dist(o[0], x, y) < 0.6 and o[1] != net][:6])
            if in_plane(net, vx, vy) and all(B.clear(vx, vy, LL, net, "via", 0.3) for LL in (F, IN2, BOT)) and \
                    all(B.clear(x, y, F, net, "track", w / 2) for x, y in pts):
                B.track([(cx, cy), (vx, vy)], w, net)
                B.via(vx, vy, net)
                done[0] += 1
                return True
        return False

    # ================================================================ supply nets without a plane
    pads_of = {}
    for f in B.b.GetFootprints():
        for p in f.Pads():
            n = p.GetNetname().lstrip("/")
            if n:
                pads_of.setdefault(n, []).append((f.GetReference(), p.GetNumber()))

    def mst(net, seeds, extra_goals=()):
        """Connect every pad of `net` to the growing tree, nearest first."""
        todo = [p for p in pads_of.get(net, []) if p not in seeds]
        tree = list(seeds)
        while todo:
            best = None
            for p in todo:
                px, py = B.padxy(*p)
                for q in tree:
                    qx, qy = B.padxy(*q)
                    d = math.hypot(px - qx, py - qy)
                    if best is None or d < best[0]:
                        best = (d, p, q)
            _, p, q = best
            todo.remove(p)
            ok = go(net, p, [pad_box(B, *t) for t in tree] + list(extra_goals),
                    box=grow(union(pad_box(B, *p), pad_box(B, *q)), 5.0))
            if ok:
                tree.append(p)
        return tree

    # ================================================================ every other plane-net pad
    handled = DRV_REFS
    early = [("+3V3D", ("U9", "26")), ("GND", ("U1", "47"))]      # boxed in once their neighbours escape
    for net, pad in early:
        if not go(net, pad, plane=True) and dogbone(net, *pad):
            failed.pop()
    for net in ("GND", "AGND", "+3V3D", "+3V3A", "GND_ISO", "GND_FIELD", "PGND", "VBUS"):
        for ref, n in pads_of.get(net, []):
            if ref in handled or (net, (ref, n)) in early:
                continue
            p = B.pad(ref, n)
            if p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
                continue                                   # through-hole pads join the planes directly
            cx, cy = B.padxy(ref, n)
            if any(o[1].lstrip("/") == net and o[3] in ("track", "via", "pour") and dist(o[0], cx, cy) <= 0.05
                   for o in B.obs.get((F, int(math.floor(cx / 2)), int(math.floor(cy / 2))), ())):
                continue                                   # already on copper of its own net (power stage, input)
            x, y = B.padxy(ref, n)
            if in_plane(net, x, y):
                if not go(net, (ref, n), plane=True, box=grow(pad_box(B, ref, n), 3.5)):
                    failed.pop()                                   # retry with a wider search area
                    if not go(net, (ref, n), plane=True, box=grow(pad_box(B, ref, n), 8.0)):
                        if dogbone(net, ref, n):
                            failed.pop()
            else:
                go(net, (ref, n), plane=True, wide=ref in BRAKE_REFS)

    # connectors carry two pads both numbered "MP": the loop above reached only the first one
    for f in B.b.GetFootprints():
        mps = [p for p in f.Pads() if p.GetNumber() == "MP" and p.GetNetname()]
        for p in mps[1:]:
            net = p.GetNetname().lstrip("/")
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD and net in planes:
                x, y = pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y)
                go(net, p, plane=True, box=None if not in_plane(net, x, y) else grow(pad_box(B, p), 4.0),
                   wide=f.GetReference() in BRAKE_REFS)

    # long supply traces last: they detour around the short plane escapes
    mst("+5V", [("C21", 1), ("C22", 1), ("L1", 2), ("R19", 1)], [(56.2, 1.6, 67.2, 6.3)])
    for net in ("+5V_A", "+5V_ENC", "VISO", "VISO_RAW", "GND_ISO_RAW"):
        if net in pads_of:
            mst(net, [pads_of[net][0]])

    pcbnew.ZONE_FILLER(B.b).Fill(B.b.Zones())
    B.b.Save(pcb_path)
    print(f"supplies: routed {done[0]} connections; failed {len(failed)}: {failed}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "."))
