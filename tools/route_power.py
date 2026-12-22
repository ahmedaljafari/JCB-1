"""
Route the JCB-1 power stage (run with KiCad's Python, after gen_pcb.py).

  * Copper pours (solid pad connection) for the hot loop of each half-bridge column:
      top:    PGND (cap returns) | VBUS (caps -> HS drain tab) | PH_x (HS source -> LS drain tab)
              | SRC_x (LS source -> shunt) | PGND (shunt return) | PH_x (down to J2)
      bottom: PH_x from the switch node down to J2 (the shunts sit in between on top)
    plus via arrays into the In1/In4 PGND and In3 VBUS planes.
  * Gate drive and Kelvin sense from the DRV8353 drawn as real traces (they share nets with
    the pours/planes, so the ratsnest would never ask for them):
      GHx/GLx -> gate resistors -> FET gate pins, SHx from the HS source, SPx/SNx as a pair
      from the inner edges of each shunt's pads.  Routed by a 2-layer grid maze router
      (top only around U3 and at the targets, In2 everywhere else).
Usage: python route_power.py <project_dir>
"""
import heapq
import math
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_pcb import PHASE_PARTS, PHASE_X, Y_HS, Y_LS  # noqa: E402

F, IN2, BOT = pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu
LAYERS = (F, IN2, BOT)
GRID = 0.25
VIA_D, VIA_DRILL = 0.6, 0.3
PVIA_D, PVIA_DRILL = 0.8, 0.4          # power stitching vias
CLASS_CL = {"POWER": 0.6, "GATE": 0.2, "KELVIN": 0.15, "Default": 0.15, "ISO": 0.2, "FIELD": 0.2}
WIDTH = {"GATE": 0.4, "POWER": 0.2, "KELVIN": 0.2, "Default": 0.4, "ISO": 0.25, "FIELD": 0.25}   # POWER here = thin sense taps
FINE_REFS = ("U3", "U2")                # DRV8353 VQFN-48 and LM5069 MSOP-10, both 0.5 mm pitch
FINE_W = 0.25                           # inside U3's courtyard (0.5 mm pin pitch)


def M(v):
    return pcbnew.FromMM(v)


def P(x, y):
    return pcbnew.VECTOR2I(M(x), M(y))


def fine_w(net):
    """Track width next to U3's 0.5 mm-pitch pins (gate drive keeps the 0.3 mm DRU minimum)."""
    return 0.3 if net_class(net) == "GATE" else FINE_W


REAL_CLASS = {}                          # net -> netclass from the project (filled by Board)
BARRIER = {"FIELD": 4.0, "ISO": 8.0}     # DRU isolation rules: this class vs any other class


def net_class(name):
    n = name.lstrip("/")
    if n in ("VIN", "VBUS", "PGND", "VSNS") or n.startswith(("PH_", "SRC_")):
        return "POWER"
    if (n.startswith(("GH", "GL")) and len(n) == 3) or n.startswith("G_"):
        return "GATE"
    if REAL_CLASS.get(n) in ("ISO", "FIELD"):
        return REAL_CLASS[n]
    return "Default"


class Board:
    def __init__(self, path):
        self.b = pcbnew.LoadBoard(path)
        self.path = path
        self.nets = {}
        self.barrier_obs = []   # obstacles of FIELD / ISO nets (checked board-wide, the rules are 4 / 8 mm)
        for n in self.b.GetNetsByNetcode().values():
            REAL_CLASS[n.GetNetname().lstrip("/")] = n.GetNetClassName()
            self.nets[n.GetNetname()] = n
            self.nets[n.GetNetname().lstrip("/")] = n
        self.fp = {f.GetReference(): f for f in self.b.GetFootprints()}
        self.obs = {}           # bucket -> list of obstacles
        self.power_rects = []
        self.vias = []
        self.columns = []       # (x0,y0,x1,y1,phase): half-bridge columns, only entered by their own phase
        for f in self.b.GetFootprints():
            for p in f.Pads():
                bb = p.GetBoundingBox()
                layers = [F, IN2, BOT] if p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) else \
                    [L for L in (F, BOT) if p.IsOnLayer(L)]
                r = (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()))
                for L in layers:
                    self.add_obs(("rect", r), L, p.GetNetname(), "pad", f.GetReference())
        crt = self.fp["U3"].GetCourtyard(pcbnew.F_CrtYd).BBox()
        self.u3 = (pcbnew.ToMM(crt.GetX()), pcbnew.ToMM(crt.GetY()), pcbnew.ToMM(crt.GetRight()), pcbnew.ToMM(crt.GetBottom()))
        self.fine = []          # courtyards of 0.5 mm-pitch ICs (DRU rules allow 0.15 mm to their pads)
        for ref in FINE_REFS:
            c = self.fp[ref].GetCourtyard(pcbnew.F_CrtYd).BBox()
            self.fine.append((pcbnew.ToMM(c.GetX()), pcbnew.ToMM(c.GetY()), pcbnew.ToMM(c.GetRight()), pcbnew.ToMM(c.GetBottom())))

    def load_existing(self):
        """Index the tracks, vias and F/B pours already on the board (from earlier routing scripts)."""
        for t in self.b.GetTracks():
            net = t.GetNetname()
            if t.GetClass() == "PCB_VIA":
                p = t.GetPosition()
                for L in LAYERS:
                    self.add_obs(("circle", (pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)), pcbnew.ToMM(t.GetWidth(F)) / 2), L, net, "via")
                self.vias.append((pcbnew.ToMM(p.x), pcbnew.ToMM(p.y), net.lstrip("/")))
            elif t.GetLayer() in LAYERS:
                a, b = t.GetStart(), t.GetEnd()
                self.add_obs(("seg", (pcbnew.ToMM(a.x), pcbnew.ToMM(a.y)), (pcbnew.ToMM(b.x), pcbnew.ToMM(b.y)),
                              pcbnew.ToMM(t.GetWidth()) / 2), t.GetLayer(), net, "track")
        for z in self.b.Zones():
            for L in (F, BOT):
                if not z.IsOnLayer(L) or z.GetIsRuleArea():
                    continue
                fp = z.GetFilledPolysList(L)
                for i in range(fp.OutlineCount()):
                    bb = fp.Outline(i).BBox()
                    r = (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()))
                    self.add_obs(("rect", r), L, z.GetNetname(), "pour")
                    self.power_rects.append(r + (z.GetNetname().lstrip("/"), L,
                                                 [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]))

    def pad(self, ref, num):
        for p in self.fp[ref].Pads():
            if p.GetNumber() == str(num):
                return p
        raise KeyError((ref, num))

    def padxy(self, ref, num):
        p = self.pad(ref, num).GetPosition()
        return pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)

    # ---------------------------------------------------------------- primitives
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
        if REAL_CLASS.get(net.lstrip("/")) in BARRIER:
            self.barrier_obs.append((layer, o))
        for i in range(int(math.floor(x0 / 2)) - 1, int(math.floor(x1 / 2)) + 2):
            for j in range(int(math.floor(y0 / 2)) - 1, int(math.floor(y1 / 2)) + 2):
                self.obs.setdefault((layer, i, j), []).append(o)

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
            self.b.Add(t)
            self.add_obs(("seg", (ax, ay), (bx, by), width / 2), layer, net, "track")

    def via(self, x, y, net, d=VIA_D, drill=VIA_DRILL):
        key = net.lstrip("/")
        for (vx, vy, vn) in self.vias:
            if vn == key and math.hypot(vx - x, vy - y) < 0.9:
                return (vx, vy)             # reuse the same-net via next to this spot (caller links to it)
        self.vias.append((x, y, key))
        v = pcbnew.PCB_VIA(self.b)
        v.SetPosition(P(x, y))
        v.SetDrill(M(drill))
        v.SetWidth(M(d))
        v.SetNet(self.nets[net])
        self.b.Add(v)
        for L in LAYERS:
            self.add_obs(("circle", (x, y), d / 2), L, net, "via")
        return (x, y)

    def zone(self, net, layer, pts, priority):
        z = pcbnew.ZONE(self.b)
        z.SetLayer(layer)
        z.SetNet(self.nets[net])
        z.SetAssignedPriority(priority)
        ol = z.Outline()
        ol.NewOutline()
        for x, y in pts:
            ol.Append(M(x), M(y))
        z.SetLocalClearance(M(0.6))
        z.SetMinThickness(M(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        z.SetZoneName(f"{net.lstrip('/')}_{'F' if layer == F else 'B'}")
        self.b.Add(z)
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        self.power_rects.append((min(xs), min(ys), max(xs), max(ys), net.lstrip("/"), layer, list(pts)))

    # ---------------------------------------------------------------- clearance
    def in_u3(self, x, y, m=0.0):
        x0, y0, x1, y1 = self.u3
        return x0 - m <= x <= x1 + m and y0 - m <= y <= y1 + m

    def clear(self, x, y, layer, net, kind, half):
        """True if a track (kind 'track', half-width) or via (half = radius) of `net` may sit at (x, y)."""
        mycls = net_class(net)
        inside = self.in_u3(x, y, 2.3) or any(b[0] - 1 <= x <= b[2] + 1 and b[1] - 1 <= y <= b[3] + 1 for b in self.fine[:len(FINE_REFS)])
        near_fine = any(b[0] - 1 <= x <= b[2] + 1 and b[1] - 1 <= y <= b[3] + 1 for b in self.fine)
        for o in self.obs.get((layer, int(math.floor(x / 2)), int(math.floor(y / 2))), ()):
            shape, onet, ocls, okind, oref = o
            if onet.lstrip("/") == net.lstrip("/") and onet:
                continue
            if okind == "tievia" and kind != "via":
                continue
            if oref in FINE_REFS:
                req = 0.15
            elif mycls == "POWER" or (ocls == "POWER" and (okind == "track" or (okind == "via" and shape[2] < 0.35))):
                # sense taps: thin tracks and 0.6 mm vias of power nets (DRU rule "Sense taps on power nets")
                req = 0.2
            else:
                req = max(CLASS_CL[mycls], CLASS_CL[ocls])
            if (REAL_CLASS.get(net.lstrip("/")) == "ANALOG" and (ocls == "GATE" or onet.lstrip("/").startswith("PH_"))) or \
                    (REAL_CLASS.get(onet.lstrip("/")) == "ANALOG" and (mycls == "GATE" or net.lstrip("/").startswith("PH_"))):
                req = max(req, 1.5)         # DRU "Keep analog away from switch nodes"
            margin = 0.0 if inside else (getattr(self, 'fine_margin', 0.05) if near_fine else 0.06)
            if dist(shape, x, y) < req + half + margin:
                return False
        return self.barrier_ok(x, y, layer, net, half)

    def barrier_ok(self, x, y, layer, net, half):
        """DRU isolation rules (FIELD 4 mm, ISO 8 mm): a net of one of these classes against any other net."""
        mine = REAL_CLASS.get(net.lstrip("/"))
        if mine in BARRIER:
            d = BARRIER[mine]
            r = int(math.ceil(d / 2)) + 1
            bx, by = int(math.floor(x / 2)), int(math.floor(y / 2))
            for i in range(bx - r, bx + r + 1):
                for j in range(by - r, by + r + 1):
                    for o in self.obs.get((layer, i, j), ()):
                        if o[1] and REAL_CLASS.get(o[1].lstrip("/")) != mine and dist(o[0], x, y) < d + half:
                            return False
            return True
        for L, o in self.barrier_obs:
            if L == layer and o[1].lstrip("/") != net.lstrip("/") and dist(o[0], x, y) < BARRIER[REAL_CLASS[o[1].lstrip("/")]] + half:
                return False
        return True


def near_poly(pts, x, y, m):
    """Point inside the polygon, or within m of its outline."""
    inside = False
    n = len(pts)
    for i in range(n):
        (ax, ay), (bx, by) = pts[i], pts[(i + 1) % n]
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
        if dist(("seg", (ax, ay), (bx, by), 0.0), x, y) < m:
            return True
    return inside


def dist(shape, x, y):
    if shape[0] == "rect":
        x0, y0, x1, y1 = shape[1]
        dx = max(x0 - x, 0, x - x1)
        dy = max(y0 - y, 0, y - y1)
        return math.hypot(dx, dy)
    if shape[0] == "circle":
        (cx, cy), r = shape[1], shape[2]
        return max(0.0, math.hypot(x - cx, y - cy) - r)
    (ax, ay), (bx, by), h = shape[1], shape[2], shape[3]
    vx, vy = bx - ax, by - ay
    L2 = vx * vx + vy * vy
    t = 0 if L2 == 0 else max(0, min(1, ((x - ax) * vx + (y - ay) * vy) / L2))
    return max(0.0, math.hypot(x - ax - t * vx, y - ay - t * vy) - h)


# -------------------------------------------------------------------- router
class Router:
    BOX = (36.0, 16.0, 73.0, 70.0)

    def __init__(self, B):
        self.B = B

    def width(self, net, x, y):
        return fine_w(net) if self.B.in_u3(x, y, 2.3) else WIDTH[net_class(net)]

    def route(self, net, start_pad, goal_cells, goal_layer, windows, any_via_goal=False, phase=None, near=None,
              via_goal=None, hint=None):
        corridor = (PHASE_X[phase] - 3.3, PHASE_X[phase] + 9.0) if phase else None
        """start_pad: (ref, num) on F. goal_cells: set of grid cells on goal_layer."""
        B = self.B
        if isinstance(start_pad, tuple) and start_pad[0] == "XY":   # start at an existing via (fan-out), on the inner layers
            starts = [(round(start_pad[1] / GRID), round(start_pad[2] / GRID))]
            start_layers = (IN2, BOT)
        else:
            sp = B.pad(*start_pad) if isinstance(start_pad, tuple) else start_pad
            bb = sp.GetBoundingBox()
            sx0, sy0, sx1, sy1 = (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()),
                                  pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()))
            starts = [(i, j) for i in range(math.ceil(sx0 / GRID), math.floor(sx1 / GRID) + 1)
                      for j in range(math.ceil(sy0 / GRID), math.floor(sy1 / GRID) + 1)]
            legal = [c for c in starts if B.clear(c[0] * GRID, c[1] * GRID, F, net, "track", self.width(net, c[0] * GRID, c[1] * GRID) / 2)]
            starts = legal or starts
            start_layers = (F,)
        cache = {}

        def ok(c, L, kind):
            key = (c, L, kind)
            if key not in cache:
                x, y = c[0] * GRID, c[1] * GRID
                bx0, by0, bx1, by1 = self.BOX
                if not (bx0 <= x <= bx1 and by0 <= y <= by1):
                    cache[key] = False
                elif L != F and corridor and y > 36.0 and not (corridor[0] <= x <= corridor[1]):
                    cache[key] = False
                elif L != F and any(r[0] <= x <= r[2] and r[1] <= y <= r[3] and not
                                    (r[4] == phase and near and math.hypot(x - near[0], y - near[1]) < near[2])
                                    for r in B.columns):
                    cache[key] = False
                elif L == F and not (B.in_u3(x, y, 2.0) or (44.0 <= x <= 73.0 and 18.0 <= y <= 35.4) or any(w[0] <= x <= w[2] and w[1] <= y <= w[3] for w in windows)):
                    cache[key] = False
                elif any(r[0] - 0.75 <= x <= r[2] + 0.75 and r[1] - 0.75 <= y <= r[3] + 0.75
                         and r[4] != net.lstrip("/") and (kind == "via" or (r[5] == L and L == BOT))
                         and near_poly(r[6], x, y, 0.75)
                         for r in B.power_rects):
                    cache[key] = False
                elif kind == "via":
                    rad = VIA_D / 2
                    cache[key] = all(B.clear(x, y, LL, net, "via", rad) for LL in LAYERS)
                else:
                    cache[key] = B.clear(x, y, L, net, "track", self.width(net, x, y) / 2)
            return cache[key]

        goals = list(goal_cells)

        def h(c):
            if hint:                        # via_goal search: head for the target region
                x, y = c[0] * GRID, c[1] * GRID
                return math.hypot(max(hint[0] - x, 0, x - hint[2]), max(hint[1] - y, 0, y - hint[3])) / GRID * 0.9
            if any_via_goal or not goals:
                return 0
            return min(abs(c[0] - g[0]) + abs(c[1] - g[1]) for g in goals) * getattr(self, 'h_weight', 0.9)

        openh, best, prev = [], {}, {}
        for s in starts:
            for SL in start_layers:
                node = (s, SL)
                best[node] = 0
                heapq.heappush(openh, (h(s), 0, node))
        dirs = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.42), (1, -1, 1.42), (-1, 1, 1.42), (-1, -1, 1.42)]
        n_exp = 0
        while openh:
            f, g, node = heapq.heappop(openh)
            if g > best.get(node, 1e18):
                continue
            c, L = node
            if (L == goal_layer and c in goal_cells) or (any_via_goal and L == IN2) or \
                    (via_goal and via_goal(c[0] * GRID, c[1] * GRID) and ok(c, L, "via")):
                path = [node]
                while node in prev:
                    node = prev[node]
                    path.append(node)
                return path[::-1]
            n_exp += 1
            if n_exp > getattr(self, 'max_exp', 400000):
                break
            for dx, dy, cost in dirs:
                n = ((c[0] + dx, c[1] + dy), L)
                if not ok(n[0], L, "track"):
                    continue
                if dx and dy and not (ok((c[0] + dx, c[1]), L, "track") or ok((c[0], c[1] + dy), L, "track")):
                    continue
                hug = 0.0
                if corridor and near and L != F and n[0][1] * GRID > 36.0:
                    hug = 0.12 * max(0.0, n[0][0] * GRID - (corridor[0] + 6.6))
                ng = g + cost + hug + (0.3 if L == F and not B.in_u3(*[v * GRID for v in c]) else 0) + (0.2 if L == BOT else 0)
                if ng < best.get(n, 1e18):
                    best[n] = ng
                    prev[n] = node
                    heapq.heappush(openh, (ng + h(n[0]), ng, n))
            for other in LAYERS:
                if other == L:
                    continue
                n = (c, other)
                if ok(c, L, "via") and ok(c, other, "track"):
                    ng = g + 10
                    if ng < best.get(n, 1e18):
                        best[n] = ng
                        prev[n] = node
                        heapq.heappush(openh, (ng + h(c), ng, n))
        if goals and os.environ.get("ROUTE_DEBUG"):
            g0 = goals[0]
            cl = min(best, key=lambda nd: abs(nd[0][0] - g0[0]) + abs(nd[0][1] - g0[1]))
            if os.environ.get("ROUTE_DEBUG") == "2":
                for x, y in ((cl[0][0] * GRID - GRID, cl[0][1] * GRID), (cl[0][0] * GRID, cl[0][1] * GRID + GRID), (cl[0][0] * GRID + GRID, cl[0][1] * GRID)):
                    blk = [(o[4], o[1], o[3], round(dist(o[0], x, y), 3)) for o in B.obs.get((cl[1], int(x // 2), int(y // 2)), ())
                           if o[1].lstrip("/") != net and dist(o[0], x, y) < 0.9]
                    print("     ", (x, y), blk[:5])
            print("   via@goal", ok(g0, IN2, "via"), "F@goal", ok(g0, F, "track"),
                  [B.clear(g0[0] * GRID, g0[1] * GRID, LL, net, "via", VIA_D / 2) for LL in LAYERS],
                  [r for r in B.power_rects if r[0] - 0.75 <= g0[0] * GRID <= r[2] + 0.75 and r[1] - 0.75 <= g0[1] * GRID <= r[3] + 0.75])
            print("  FAIL", net, "goal", (g0[0] * GRID, g0[1] * GRID), "closest", (cl[0][0] * GRID, cl[0][1] * GRID), cl[1], "expanded", n_exp)
        return None

    def commit(self, net, path, start_xy, end_xy=None):
        B = self.B
        pts = [(c[0] * GRID, c[1] * GRID, L) for c, L in path]
        if start_xy:                       # leave the start pad from its centre
            B.track([start_xy, pts[0][:2]], self.width(net, *start_xy), net, F)
        run = [pts[0]]
        for p in pts[1:]:
            if p[2] != run[-1][2]:
                self.flush(net, run)
                v = B.via(p[0], p[1], net)
                if v != (p[0], p[1]):       # an existing same-net via close by: link to it on both layers
                    w = min(self.width(net, p[0], p[1]), 0.25)
                    B.track([(p[0], p[1]), v], w, net, run[-1][2])
                    B.track([(p[0], p[1]), v], w, net, p[2])
                run = [p]
            else:
                run.append(p)
        self.flush(net, run)
        if end_xy:
            B.track([pts[-1][:2], end_xy], self.end_width(net, end_xy), net, pts[-1][2])

    def end_width(self, net, xy):
        return WIDTH[net_class(net)]

    def flush(self, net, run):
        if len(run) < 2:
            return
        # merge collinear steps; split where the width changes (U3 courtyard boundary)
        seg = [run[0]]
        for a, b, c in zip(run, run[1:], run[2:]):
            d1 = (round((b[0] - a[0]) / GRID), round((b[1] - a[1]) / GRID))
            d2 = (round((c[0] - b[0]) / GRID), round((c[1] - b[1]) / GRID))
            if d1 != d2 or self.width(net, *a[:2]) != self.width(net, *c[:2]):
                seg.append(b)
        seg.append(run[-1])
        for a, b in zip(seg, seg[1:]):
            w = min(self.width(net, *a[:2]), self.width(net, *b[:2]))
            self.B.track([a[:2], b[:2]], w, net, a[2])


def fanout(B, pins, out, lat, pitch=1.3, step=0.3, shift=0.0):
    """Classic QFN dog-bone fan-out on F.Cu: straight out of each pin, the outer pins turn first,
    45-degree diagonals spread the 0.5 mm pin pitch to `pitch`, one via per pin in a single row.
    Returns {pin: (via_x, via_y)}."""
    n = len(pins)
    spread = pitch - 0.5
    c = (n - 1) / 2 - shift / spread
    maxo = max(abs(i - c) for i in range(n))
    depth = max(step + step * (maxo - abs(i - c)) + spread * abs(i - c) for i in range(n)) + 0.5
    vias = {}
    for i, pin in enumerate(pins):
        net = B.pad("U3", pin).GetNetname()
        px, py = B.padxy("U3", pin)
        tip = (px + out[0] * 0.44, py + out[1] * 0.44)
        o = i - c
        t = step + step * (maxo - abs(o))
        L = spread * abs(o)
        sg = 1 if o > 0 else -1
        p1 = (tip[0] + out[0] * t, tip[1] + out[1] * t)
        # via pitch = pin pitch 0.5 + spread, centred on the pin group
        v = (tip[0] + out[0] * depth + lat[0] * spread * o, tip[1] + out[1] * depth + lat[1] * spread * o)
        v = (round(v[0] / GRID) * GRID, round(v[1] / GRID) * GRID)
        # diagonal ends where the lateral offset of the via is reached
        lat_need = abs((v[0] - p1[0]) * lat[0] + (v[1] - p1[1]) * lat[1])
        p2 = (p1[0] + out[0] * lat_need + lat[0] * sg * lat_need, p1[1] + out[1] * lat_need + lat[1] * sg * lat_need)
        B.track([(px, py), p1, p2, v], fine_w(net), net)
        B.via(v[0], v[1], net)
        vias[pin] = v
    return vias


def cells_in(x0, y0, x1, y1):
    return {(i, j) for i in range(math.ceil(x0 / GRID), math.floor(x1 / GRID) + 1)
            for j in range(math.ceil(y0 / GRID), math.floor(y1 / GRID) + 1)}


def main(projdir):
    pcb_path = os.path.join(projdir, "JCB-1.kicad_pcb")
    B = Board(pcb_path)
    yh_pins, yl_pins = Y_HS + 2.9, Y_LS + 2.9
    jx = {B.pad("J2", n).GetNetname().lstrip("/")[-1]: B.padxy("J2", n)[0] for n in (1, 2, 3)}
    u3_pins = {"A": dict(GH=8, SH=9, GL=10, SP=11, SN=12), "B": dict(GH=17, SH=16, GL=15, SP=14, SN=13),
               "C": dict(GH=18, SH=19, GL=20, SP=21, SN=22)}
    tasks = []
    for ph, (hs, ls, rs, rgh, rgl, ca, cb) in PHASE_PARTS.items():
        x0 = PHASE_X[ph]
        PH, SRC = f"PH_{ph}", f"SRC_{ph}"
        # ---- pours (top)
        B.zone("PGND", F, rect(x0 - 3.1, 36.6, x0 + 3.1, 40.4), 1)                 # cap returns
        B.zone("VBUS", F, rect(x0 - 3.1, 41.6, x0 + 3.1, 49.15), 1)                # caps -> HS drain
        B.zone(PH, F, rect(x0 - 3.0, 49.75, x0 + 3.0, 57.4), 3)                    # switch node
        B.zone(SRC, F, rect(x0 - 3.0, 58.05, x0 + 3.0, 61.75), 3)                  # LS source -> shunt
        B.zone("PGND", F, rect(x0 - 3.0, 65.9, x0 + 3.0, 69.4), 1)                 # shunt return
        # ---- phase outputs to J2: column, jog, neck (top from below the shunt, bottom from the switch node)
        shape = "straight" if abs(jx[ph] - x0) < 3 else ("left" if jx[ph] < x0 else "right")
        neck = (jx[ph] - 1.2, jx[ph] + 1.2) if shape == "straight" else (jx[ph] - 1.1, jx[ph] + 1.1)
        B.columns.append((x0 - 3.3, 36.0, x0 + 3.3, 70.0, ph))
        for layer, ytop in ((F, 70.0), (pcbnew.B_Cu, 49.75)):
            if shape == "straight":
                poly = [(x0 - 3.0, ytop), (x0 + 3.0, ytop), (x0 + 3.0, 72.9), (neck[1], 72.9), (neck[1], 82.2),
                        (neck[0], 82.2), (neck[0], 72.9), (x0 - 3.0, 72.9)]
            elif shape == "left":
                poly = [(x0 - 3.0, ytop), (x0 + 3.0, ytop), (x0 + 3.0, 76.0), (neck[1], 76.0), (neck[1], 82.2),
                        (neck[0], 82.2), (neck[0], 73.5), (x0 - 3.0, 73.5)]
            else:
                poly = [(x0 - 3.0, ytop), (x0 + 3.0, ytop), (x0 + 3.0, 73.5), (neck[1], 73.5), (neck[1], 82.2),
                        (neck[0], 82.2), (neck[0], 76.0), (x0 - 3.0, 76.0)]
            if layer != F:
                # B.Cu carries the phase current from the switch node down to J2: widen it to the right
                # where it passes the shunt's PGND vias and the Kelvin vias
                i = poly.index((x0 + 3.0, ytop)) + 1
                poly[i:i] = [(x0 + 3.0, 61.0), (x0 + 5.2, 61.0), (x0 + 5.2, 70.5), (x0 + 3.0, 70.5)]
            B.zone(PH, layer, poly, 3)
        # ---- via arrays
        for k in range(-2, 3):
            for y in (37.25, 38.25):
                B.via(x0 + 1.2 * k, y, "PGND", PVIA_D, PVIA_DRILL)
        for dx in (-1.5, 0.0, 1.5):                                                # HS drain tab -> In3 VBUS
            for y in (45.4, 46.65, 47.9):
                B.via(x0 + dx, y, "VBUS", PVIA_D, PVIA_DRILL)
        for dx in (-2.2, -1.1, 0.0):                                               # switch node -> bottom pour
            B.via(x0 + dx, 51.8, PH, PVIA_D, PVIA_DRILL)
        for dx in (-1.5, 0.0, 1.5):                                                # LS drain tab -> bottom pour
            for y in (53.6, 54.85, 56.1):
                B.via(x0 + dx, y, PH, PVIA_D, PVIA_DRILL)
        # shunt return -> In1/In4, kept left of x0+0.4 so the B.Cu phase pour keeps a 3.6 mm channel past them
        for dx in (-2.4, -1.2, 0.0):
            for y in (68.1, 69.0):
                B.via(x0 + dx, y, "PGND", PVIA_D, PVIA_DRILL)
        B.via(x0 - 2.4, 66.9, "PGND", PVIA_D, PVIA_DRILL)
        for dx in (-2.0, -0.7, 0.7, 2.0):                                          # top/bottom phase stitching
            for y in (71.0, 72.2):
                B.via(x0 + dx, y, PH, PVIA_D, PVIA_DRILL)
        # ---- gate resistor -> FET gate (top)
        gx, _ = B.padxy(hs, 4)
        B.track([B.padxy(rgh, 2), (gx, yh_pins)], 0.4, f"G_{ph}H")
        B.track([B.padxy(rgl, 2), (gx, yl_pins)], 0.4, f"G_{ph}L")
        # ---- Kelvin taps
        sh = (x0 + 1.0, 51.75)
        B.via(*sh, PH)
        sp, sn = (x0 - 0.5, 62.5), (x0 + 0.5, 65.25)
        B.via(*sp, SRC)
        B.via(*sn, "PGND")
        B.track([sp, (x0 - 0.5, 61.3)], 0.25, SRC)
        B.track([sn, (x0 + 0.5, 66.6)], 0.25, "PGND")
        pins = u3_pins[ph]
        tasks += [
            (ph, f"GH{ph}", pins["GH"], ("F", rgh, 1)),
            (ph, PH, pins["SH"], ("V", sh)),
            (ph, f"GL{ph}", pins["GL"], ("F", rgl, 1)),
            (ph, SRC, pins["SP"], ("V", sp)),
            (ph, "PGND", pins["SN"], ("V", sn)),
        ]
    # bulk capacitors: via grids in both pads
    for ref in ("C1", "C2"):
        for num, net in ((1, "VBUS"), (2, "PGND")):
            cx, cy = B.padxy(ref, num)
            for dx in (-2.2, 0, 2.2):
                for dy in (-3.0, 0, 3.0):
                    B.via(cx + dx, cy + dy, net, PVIA_D, PVIA_DRILL)

    R = Router(B)
    ux, uy = B.padxy("U3", 49)
    fan_via = fanout(B, [8, 9, 10, 11, 12], (-1, 0), (0, 1), shift=0.85) | \
        fanout(B, list(range(13, 23)), (0, 1), (1, 0))
    done, failed = 0, []
    # nested fan-out: every trace heads down and to the right, so on each side of U3 the outermost
    # pin goes first (south side: rightmost first; west side: lowest first) and the rest nest inside
    def fan_key(t):
        px, py = B.padxy("U3", t[2])
        return (0, -px) if py > uy + 2 else (1, -py)
    order = sorted(tasks, key=fan_key)
    for ph, net, pin, goal in order:
        if goal[0] == "F":
            gp = B.pad(goal[1], goal[2])
            bb = gp.GetBoundingBox()
            g = (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()))
            cells = cells_in(*g)
            win = [(g[0] - 1.6, g[1] - 2.6, g[2] + 2.6, g[3] + 2.6)]
            path = R.route(net, ("XY",) + fan_via[pin], cells, F, win, phase=ph)
            end = B.padxy(goal[1], goal[2])
            end_layer_xy = end
        else:
            vx, vy = goal[1]
            cells = {(round(vx / GRID), round(vy / GRID))}
            path = R.route(net, ("XY",) + fan_via[pin], cells, IN2, [], phase=ph, near=(vx, vy, 4.2))
            end_layer_xy = None
        if path is None:
            failed.append((net, pin))
            continue
        R.commit(net, path, None, end_layer_xy)
        done += 1
    # DRV8353 supply / ground pins straight into the planes
    for pin, net in ():                     # U3 supply pins: see route_supply.py
        path = R.route(net, ("U3", pin), set(), IN2, [], any_via_goal=True)
        if path is None:
            failed.append((net, pin))
            continue
        R.commit(net, path, B.padxy("U3", pin))
        done += 1
    # fill the pours before saving: KiCad gives a via that touches no copper of its own net the net
    # of the plane it passes through, so the stitching vias must already sit in their filled pours
    pcbnew.ZONE_FILLER(B.b).Fill(B.b.Zones())
    B.b.Save(pcb_path)
    print(f"routed {done} connections; failed: {failed}")
    return 1 if failed else 0


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "."))
