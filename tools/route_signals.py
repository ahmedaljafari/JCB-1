"""Route the signal nets of JCB-1 (run with KiCad's Python, after route_supply.py).

Every net that is still split into more than one copper island gets joined, island by island, nearest
pair first (a Prim tree over the islands). Order: the DRV8353 gate drives first (GATE class, 0.4 mm,
0.3 mm at the fine-pitch pins), then the other nets shortest first. Signal tracks are 0.2 mm on F.Cu,
In2.Cu and B.Cu; each connection first searches a box around its two ends and widens it on failure.
The router keeps the DRU rules it knows: netclass clearances, 1.5 mm analog-to-gate, 4 mm STO field
and 8 mm CAN isolation barriers.
Differential pairs (CAN, BiSS MA/SLO) are routed as single nets: not length- or impedance-matched.
Usage: python route_signals.py <project dir>
"""
import math
import os
import time
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from route_power import BARRIER, F, LAYERS, REAL_CLASS, VIA_D, VIA_DRILL, Board, M, P, cells_in, dist, fine_w, net_class  # noqa: E402
from route_supply import BOARD, ISOLATORS, SupplyRouter, grow, pad_box, prepare, union  # noqa: E402

SUPPLY = {"BUCK_SW", "VGLS", "CPH", "CPL", "VCP", "+5V", "+5V_A", "+5V_ENC", "VISO", "VISO_RAW", "GND_ISO_RAW",
          "+3V3D", "+3V3A", "GND", "AGND", "PGND", "VBUS", "GND_ISO", "GND_FIELD", "VIN", "VSNS"}
SIG_W = 0.2
GATE_W = 0.4


class SignalRouter(SupplyRouter):
    def width(self, net, x, y):
        B = self.B
        fine = B.in_u3(x, y, 2.3) or any(b[0] - 1 <= x <= b[2] + 1 and b[1] - 1 <= y <= b[3] + 1 for b in B.fine)
        if net.lstrip("/") in EXTRA and os.environ.get("EXTRA_W"):     # supply nets joined here: "wide,fine" mm
            w, wf = (float(v) for v in os.environ["EXTRA_W"].split(","))
            return wf if fine else w
        if net_class(net) == "GATE":
            return fine_w(net) if fine else GATE_W
        if net_class(net) in ("ISO", "FIELD"):
            return 0.15 if fine else 0.25
        return 0.15 if fine else SIG_W

    def end_width(self, net, xy):
        return self.width(net, *xy)


class SigBoard(Board):
    """Board that remembers the copper each signal net gets in this pass, so it can be ripped up."""
    rec = None                                   # net currently being routed (None: not recording)

    def __init__(self, path):
        self.items, self.robs, self.owner, self.grave = {}, {}, {}, []
        super().__init__(path)

    def add_obs(self, shape, layer, net, kind, ref=""):
        if shape[0] == "rect":
            x0, y0, x1, y1 = shape[1]
        elif shape[0] == "circle":
            (cx, cy), r = shape[1], shape[2]
            x0, y0, x1, y1 = cx - r, cy - r, cx + r, cy + r
        else:
            (ax, ay), (bx, by), w = shape[1], shape[2], shape[3]
            x0, y0, x1, y1 = min(ax, bx) - w, min(ay, by) - w, max(ax, bx) + w, max(ay, by) + w
        o = (shape, net, net_class(net), kind, ref)
        keys = [(layer, i, j) for i in range(int(math.floor(x0 / 2)) - 1, int(math.floor(x1 / 2)) + 2)
                for j in range(int(math.floor(y0 / 2)) - 1, int(math.floor(y1 / 2)) + 2)]
        for k in keys:
            self.obs.setdefault(k, []).append(o)
        if REAL_CLASS.get(net.lstrip("/")) in BARRIER:
            self.barrier_obs.append((layer, o))
        if self.rec is not None:
            self.robs.setdefault(self.rec, []).append((layer, o, keys))
            self.owner[id(o)] = self.rec

    def own_existing(self, movable):
        """Register the board's existing tracks/vias of `movable` nets as rippable (index them per net)."""
        for t in self.b.GetTracks():
            net = t.GetNetname()
            if net.lstrip("/") not in movable:
                continue
            self.rec = net.lstrip("/")
            self.items.setdefault(self.rec, []).append(t)
            if t.GetClass() == "PCB_VIA":
                p = t.GetPosition()
                for L in LAYERS:
                    self.add_obs(("circle", (pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)), pcbnew.ToMM(t.GetWidth(F)) / 2), L, net, "via")
            elif t.GetLayer() in LAYERS:
                a, b = t.GetStart(), t.GetEnd()
                self.add_obs(("seg", (pcbnew.ToMM(a.x), pcbnew.ToMM(a.y)), (pcbnew.ToMM(b.x), pcbnew.ToMM(b.y)),
                              pcbnew.ToMM(t.GetWidth()) / 2), t.GetLayer(), net, "track")
            self.rec = None

    def _add(self, item):
        self.b.Add(item)
        if self.rec is not None:
            self.items.setdefault(self.rec, []).append(item)

    def track(self, pts, width, net, layer=F):
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            if abs(ax - bx) < 1e-6 and abs(ay - by) < 1e-6:
                continue
            t = pcbnew.PCB_TRACK(self.b)
            t.SetStart(P(ax, ay))
            t.SetEnd(P(bx, by))
            t.SetWidth(M(width))
            t.SetLayer(layer)
            t.SetNet(self.nets[net])
            self._add(t)
            self.add_obs(("seg", (ax, ay), (bx, by), width / 2), layer, net, "track")

    def via(self, x, y, net, d=VIA_D, drill=VIA_DRILL):
        key = net.lstrip("/")
        for (vx, vy, vn) in self.vias:
            if vn == key and math.hypot(vx - x, vy - y) < 0.9:
                return (vx, vy)
        self.vias.append((x, y, key))
        v = pcbnew.PCB_VIA(self.b)
        v.SetPosition(P(x, y))
        v.SetDrill(M(drill))
        v.SetWidth(M(d))
        v.SetNet(self.nets[net])
        self._add(v)
        for L in LAYERS:
            self.add_obs(("circle", (x, y), d / 2), L, net, "via")
        return (x, y)

    def rip(self, net):
        """Remove all copper this pass gave `net`."""
        for it in self.items.pop(net, []):
            self.b.Remove(it)
            self.grave.append(it)                # keep the wrapper alive: freeing it corrupts the board
        gone = set()
        robs = self.robs.pop(net, [])
        for layer, o, keys in robs:
            gone.add(id(o))
            self.owner.pop(id(o), None)
            for k in keys:
                lst = self.obs.get(k, [])
                for i in range(len(lst) - 1, -1, -1):
                    if lst[i] is o:
                        del lst[i]
        self.barrier_obs = [(L, o) for L, o in self.barrier_obs if id(o) not in gone]
        key = net.lstrip("/")
        vpos = {(round(o[0][1][0], 4), round(o[0][1][1], 4)) for _, o, _ in robs if o[3] == "via"}
        self.vias = [v for v in self.vias if not (v[2] == key and (round(v[0], 4), round(v[1], 4)) in vpos)]
        return gone

    def blockers(self, boxes, net, m=1.0):
        """Nets of this pass with copper within m mm of any of the boxes."""
        found = set()
        for (x0, y0, x1, y1) in boxes:
            for L in LAYERS:
                for i in range(int(math.floor((x0 - m) / 2)), int(math.floor((x1 + m) / 2)) + 1):
                    for j in range(int(math.floor((y0 - m) / 2)), int(math.floor((y1 + m) / 2)) + 1):
                        for o in self.obs.get((L, i, j), ()):
                            own = self.owner.get(id(o))
                            if own and own != net and own not in found:
                                cx, cy = min(max((x0 + x1) / 2, x0), x1), min(max((y0 + y1) / 2, y0), y1)
                                if any(dist(o[0], x, y) < m for x, y in
                                       ((x0, y0), (x1, y0), (x0, y1), (x1, y1), (cx, cy))):
                                    found.add(own)
        return found


IN3_AREA = (74.1, 26.1, 99.5, 89.0)      # In3 = +3V3D plane here; IN3_LOGIC=1 lets signals use it


def use_in3():
    """Add In3.Cu as a fourth routing layer, inside the +3V3D plane area only (the plane refills around)."""
    global LAYERS
    import route_power
    route_power.LAYERS = LAYERS = (F, route_power.IN2, pcbnew.In3_Cu, route_power.BOT)


EXTRA = set(filter(None, os.environ.get("EXTRA_NETS", "").split(",")))   # supply nets to join like signals (e.g. AGND)


def main(projdir):
    pcb_path = os.path.join(projdir, "JCB-1.kicad_pcb")
    in3 = os.environ.get("IN3_LOGIC") == "1"
    if os.environ.get("SIG_VIA"):                # e.g. "0.45,0.2": smaller signal vias (board minimum) for tight escapes
        import route_power
        d, drill = (float(v) for v in os.environ["SIG_VIA"].split(","))
        route_power.VIA_D, route_power.VIA_DRILL = d, drill
        SigBoard.via.__defaults__ = (d, drill)
    if in3:
        use_in3()
    B = SigBoard(pcb_path)
    rip_all = os.environ.get("RIP_ALL") == "1"
    movable = set()
    if rip_all:                                  # ordinary signal nets whose existing copper may be ripped up
        for n in B.b.GetNetsByNetcode().values():
            nm = n.GetNetname().lstrip("/")
            if (nm and nm not in SUPPLY and net_class(nm) == "Default" and REAL_CLASS.get(nm) != "KELVIN"
                    and not nm.startswith(("STO", "CAN", "HS_", "BUCK", "DRV_DVDD", "unconnected"))):
                movable.add(nm)
        B.load_existing()
        for k, lst in B.obs.items():             # re-index their copper with ownership, so it can be ripped up
            lst[:] = [o for o in lst if not (o[3] in ("track", "via") and o[1].lstrip("/") in movable)]
        B.own_existing(movable)
    else:
        B.load_existing()
    prepare(B)
    if in3:
        L3 = pcbnew.In3_Cu
        x0, y0, x1, y1 = IN3_AREA
        for r in ((0, 0, 120, y0), (0, y1, 120, 90), (0, y0, x0, y1), (x1, y0, 120, y1)):
            B.add_obs(("rect", r), L3, "<in3_off>", "shape")
        for f in B.b.GetFootprints():
            for p in f.Pads():
                if p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
                    bb = p.GetBoundingBox()
                    B.add_obs(("rect", tuple(pcbnew.ToMM(v) for v in (bb.GetX(), bb.GetY(), bb.GetRight(), bb.GetBottom()))),
                              L3, p.GetNetname(), "pad", f.GetReference())
    for t in B.b.GetTracks():                    # copper on layers this router does not use (In1/In4, In3 unless
        if t.GetClass() == "PCB_VIA" or t.GetLayer() in LAYERS or not pcbnew.IsCopperLayer(t.GetLayer()):
            continue                             # opened) still blocks through vias
        a, c = t.GetStart(), t.GetEnd()
        seg = ("seg", (pcbnew.ToMM(a.x), pcbnew.ToMM(a.y)), (pcbnew.ToMM(c.x), pcbnew.ToMM(c.y)), pcbnew.ToMM(t.GetWidth()) / 2)
        B.add_obs(seg, F, t.GetNetname(), "tievia")
    for spec in filter(None, os.environ.get("KEEPOUT", "").split(";")):   # "In2.Cu:x0,y0,x1,y1;..." temporary keep-outs
        lname, r = spec.split(":")
        B.add_obs(("rect", tuple(float(v) for v in r.split(","))), B.b.GetLayerID(lname), "<keepout>", "shape")
    fpz = [z for f in B.b.GetFootprints() for z in f.Zones()]
    for z in list(B.b.Zones()) + fpz:          # keepout rule areas (board and footprint, e.g. J7's)
        if not z.GetIsRuleArea():
            continue
        bb = z.GetBoundingBox()
        r = tuple(pcbnew.ToMM(v) for v in (bb.GetX(), bb.GetY(), bb.GetRight(), bb.GetBottom()))
        for L in LAYERS:
            if z.GetDoNotAllowTracks() and z.IsOnLayer(L):
                B.add_obs(("rect", r), L, "<keepout>", "shape")
            if z.GetDoNotAllowVias() and z.IsOnLayer(L):
                B.add_obs(("rect", r), L, "<keepout>", "tievia")     # blocks vias only
    R = SignalRouter(B)
    R.h_weight = 1.6                     # weighted A*: much faster through congestion, paths a little longer
    B.fine_margin = 0.02                 # 0.5 mm-pitch pins off the 0.25 mm grid need the room

    # copper islands per net (pads already joined by existing copper count as one island)
    B.b.BuildConnectivity()
    cn = B.b.GetConnectivity()
    islands = {}
    for f in B.b.GetFootprints():
        for p in f.Pads():
            net = p.GetNetname().lstrip("/")
            if not net or net.startswith("unconnected") or (net in SUPPLY and net not in EXTRA) or net.startswith(("PH_", "SRC_")):
                continue
            key = (f.GetReference(), p.GetNumber())
            isl = islands.setdefault(net, [])
            if any(key in s for s in isl):
                continue
            group, seen, stack = {key}, set(), [p]
            while stack:                             # flood the copper island through tracks, vias and zones
                it = stack.pop()
                for q in cn.GetConnectedItems(it):
                    k = q.m_Uuid.AsString()
                    if k in seen or q.GetNetname() != p.GetNetname():
                        continue
                    seen.add(k)
                    stack.append(q)
                    if q.GetClass() == "PAD" and q.GetParentFootprint():
                        group.add((q.GetParentFootprint().GetReference(), q.GetNumber()))
            for s in [s for s in isl if s & group]:
                isl.remove(s)
                group |= s
            isl.append(group)
    todo = {n: s for n, s in islands.items() if len(s) > 1}
    only = os.environ.get("ROUTE_NETS")
    if only:
        todo = {n: s for n, s in todo.items() if n in only.split(",")}
    print("split nets:", len(todo), "islands to join:", sum(len(s) - 1 for s in todo.values()), flush=True)

    def span(net):
        pts = [B.padxy(*p) for s in todo[net] for p in s]
        return max(x for x, _ in pts) - min(x for x, _ in pts) + max(y for _, y in pts) - min(y for _, y in pts)

    order = sorted(todo, key=lambda n: (net_class(n) != "GATE", span(n)))
    if os.environ.get("REVERSE") == "1":
        order.reverse()
    if os.environ.get("ORDER"):                  # explicit order: listed nets first, in that order
        first = [n for n in os.environ["ORDER"].split(",") if n in todo]
        order = first + [n for n in order if n not in first]

    def connect(net, p, tree):
        sx, sy = B.padxy(*p)
        q = min(tree, key=lambda t: math.hypot(B.padxy(*t)[0] - sx, B.padxy(*t)[1] - sy))
        cells = set()
        for t in tree:
            cells |= cells_in(*pad_box(B, *t))
        for m, cap in ((3.0, 60000), (8.0, 200000), (20.0, 700000)) + (((60.0, 3000000),) if os.environ.get("WIDE") == "1" else ()):
            R.max_exp = cap
            R.BOX = grow(union(pad_box(B, *p), pad_box(B, *q)), m)
            win = [R.BOX]
            path = R.route(net, p, cells, F, win)
            if path is not None:
                end = path[-1][0]
                ex, ey = end[0] * 0.25, end[1] * 0.25
                goal = min(tree, key=lambda t: (lambda r: math.hypot(max(r[0] - ex, 0, ex - r[2]),
                                                                     max(r[1] - ey, 0, ey - r[3])))(pad_box(B, *t)))
                R.commit(net, path, None if p[0] in ISOLATORS else (sx, sy),
                         None if goal[0] in ISOLATORS else B.padxy(*goal))
                return None
            path = R.route(net, q, cells_in(*pad_box(B, *p)), F, win)    # the other way round
            if path is not None:
                R.commit(net, path, None if q[0] in ISOLATORS else B.padxy(*q),
                         None if p[0] in ISOLATORS else (sx, sy))
                return None
        return q

    def route_net(net):
        """Join every island of `net`; returns (connections made, [(pad, nearest tree pad)] that failed)."""
        B.rec = net
        isl = [sorted(s) for s in todo[net]]
        isl.sort(key=len, reverse=True)
        tree = list(isl.pop(0))
        made, fails = 0, []
        while isl:
            best = None
            for s in isl:
                for p in s:
                    px, py = B.padxy(*p)
                    for t in tree:
                        tx, ty = B.padxy(*t)
                        d = math.hypot(px - tx, py - ty)
                        if best is None or d < best[0]:
                            best = (d, s, p)
            _, s, p = best
            isl.remove(s)
            t0 = time.time()
            q = connect(net, p, tree)
            if q is None:
                tree += s
                made += 1
            else:
                fails.append((p, q))
            print(f"  {net:12s} {p}  {'ok' if q is None else 'FAIL'}  {time.time() - t0:.1f}s", flush=True)
        B.rec = None
        return made, fails

    # Rip-up and reroute: a net that cannot finish removes the nets of this pass that crowd its failed
    # ends, routes again on the freed copper, and the removed nets go back to the front of the queue.
    queue = list(order)
    result, ripped = {}, {}
    budget = int(os.environ.get("RIP_BUDGET", "15"))
    while queue:
        net = queue.pop(0)
        made, fails = route_net(net)
        if fails and budget > 0:
            boxes = [pad_box(B, *e) for f in fails for e in f]
            victims = {v for v in B.blockers(boxes, net, float(os.environ.get("RIP_M", "1.0"))) if ripped.get(v, 0) < int(os.environ.get("RIP_MAX", "2"))}
            if victims:
                budget -= 1
                print(f"  rip-up for {net}: {sorted(victims)}", flush=True)
                B.rip(net)
                if rip_all:                          # its old copper is gone too: every pad is its own island
                    todo[net] = [{p} for s_ in islands[net] for p in s_]
                for v in victims:
                    B.rip(v)
                    ripped[v] = ripped.get(v, 0) + 1
                    result.pop(v, None)
                    if rip_all or v not in todo:     # all of v's copper is gone: all its pads re-join
                        todo[v] = [{p} for s_ in islands[v] for p in s_]
                made, fails = route_net(net)
                queue = sorted(victims, key=span) + [n for n in queue if n not in victims]
        result[net] = (made, fails)

    done = sum(m for m, _ in result.values())
    failed = [(n, f[0]) for n, (_, fs) in result.items() for f in fs]
    pcbnew.ZONE_FILLER(B.b).Fill(B.b.Zones())
    B.b.Save(pcb_path)
    print(f"signals: routed {done} connections on {len(order)} nets; failed {len(failed)}: {failed}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "."))
