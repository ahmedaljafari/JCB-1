"""
Generate the wired JCB-1 schematic from netlist.py.

* Inside every functional block, all connections are drawn as real wires
  (grid maze router: orthogonal, bend-minimising, crossings only at right angles
  with no junction, junction dots at every T).
* Signals that continue in another block are drawn as real wires too, through the
  channels between the blocks. The net label stays as a name, not as the connection.
* Supply and ground rails use KiCad power symbols (VBUS, +3V3D, PGND, GND, ...);
  neighbouring parts on the same rail are joined by a drawn rail wire.
Usage:  python gen_sch.py <output_dir>
"""
import ctypes
import heapq
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
from array import array

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import netlist  # noqa: E402
from sexpr import Sym, dump, find, symbol_pins  # noqa: E402
from sch_common import CUSTOM, PROJECT, ROOT_UUID, NO_BOM, make_custom, map_conns, resolve_symbol, uid  # noqa: E402

G = 1.27                     # routing / placement grid (mm)
STUB = 2                     # stub length in grid cells
RAIL = 60                    # longest gap (cells) bridged by a drawn supply rail in a row of parts
LEFT = 50.0                  # left margin incl. wiring channel (mm)
COL_GAP, ROW_GAP = 110.0, 55.0   # wiring channels between block columns / rows (mm)
FONT = [Sym("font"), [Sym("size"), 1.27, 1.27]]

POWER = {  # net -> power symbol
    "VIN": "power:VCC", "VBUS": "power:VCC", "+5V": "power:+5V", "+5V_A": "power:+5V", "+5V_ENC": "power:+5V",
    "+3V3D": "power:+3V3", "+3V3A": "power:+3V3", "VISO": "power:+5V",
    "GND": "power:GND", "PGND": "power:GNDPWR", "AGND": "power:GNDA", "GND_ISO": "power:GND",
    "GND_FIELD": "power:GND",
}
BLOCKS = [  # (title, regions)
    ("POWER ENTRY: hot-swap LM5069, TVS, bulk capacitors", ["PWR"]),
    ("GATE DRIVER DRV8353RS + 5 V BUCK", ["DRV"]),
    ("3-PHASE INVERTER, SHUNTS, MOTOR CONNECTOR", ["INV"]),
    ("MCU STM32G474, LDOs, SWD, WATCHDOG/STO LOGIC, SENSE FILTERS", ["LOGIC"]),
    ("SAFE TORQUE OFF: 2 x ISO1211 isolated 24 V inputs", ["ISO_STO_A", "ISO_STO_B", "FIELD"]),
    ("ENCODERS (AS5047P + BiSS-C RS-485) AND HOLDING BRAKE", ["ENC"]),
    ("6-AXIS F/T BRIDGE ACQUISITION ADS131M08", ["FT"]),
    ("ISOLATED CAN-FD ISOW1044", ["ISO_CAN", "CAN"]),
    ("MECHANICAL", ["HOLE"]),
]
DIRS = [(1, 0), (0, 1), (-1, 0), (0, -1)]


_KERNEL = []


def kernel():
    """Compile and load sch_route.c once (gcc from PATH, or from the folder in $HOSTGCC)."""
    if not _KERNEL:
        src = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sch_route.c")
        dll = os.path.join(tempfile.mkdtemp(prefix="jcb_"), "sch_route.dll")
        env = dict(os.environ, PATH=os.environ.get("HOSTGCC", "") + os.pathsep + os.environ["PATH"])
        gcc = shutil.which("gcc", path=env["PATH"])
        if not gcc:
            sys.exit("gen_sch.py needs gcc: put it in PATH or set HOSTGCC to its bin folder")
        subprocess.run([gcc, "-O2", "-shared", "-static", "-o", dll, src], check=True, env=env)
        _KERNEL.append(ctypes.CDLL(dll))
    return _KERNEL[0]


def mmv(g):
    return round(g * G, 4)


# ------------------------------------------------------------------ symbol geometry
def graphics_box(sym):
    xs, ys = [], []

    def add(x, y):
        xs.append(float(x))
        ys.append(-float(y))

    for sub in find(sym, "symbol"):
        for g in sub[2:]:
            if not isinstance(g, list):
                continue
            if g[0] == "rectangle":
                for k in ("start", "end"):
                    e = [x for x in g if isinstance(x, list) and x[0] == k][0]
                    add(e[1], e[2])
            elif g[0] in ("polyline", "bezier"):
                pts = [x for x in g if isinstance(x, list) and x[0] == "pts"][0]
                for xy in pts[1:]:
                    add(xy[1], xy[2])
            elif g[0] == "circle":
                c = [x for x in g if isinstance(x, list) and x[0] == "center"][0]
                r = float([x for x in g if isinstance(x, list) and x[0] == "radius"][0][1])
                add(float(c[1]) - r, float(c[2]) - r)
                add(float(c[1]) + r, float(c[2]) + r)
            elif g[0] == "arc":
                for k in ("start", "mid", "end"):
                    e = [x for x in g if isinstance(x, list) and x[0] == k]
                    if e:
                        add(e[0][1], e[0][2])
    if not xs:
        return None
    return min(xs), min(ys), max(xs), max(ys)


def rot(u, v, a):
    return {0: (u, v), 90: (v, -u), 180: (-u, -v), 270: (-v, u)}[a]


def pin_list(sym, a=0):
    out = []
    for p in symbol_pins(sym):
        ex, ey = rot(p["x"], -p["y"], a)
        ang = math.radians(p["angle"] + 180)
        dx, dy = rot(round(math.cos(ang)), -round(math.sin(ang)), a)
        out.append(dict(p, gx=round(ex / G), gy=round(ey / G), dx=dx, dy=dy))
    return out


def power_rotation(sym, d):
    """Rotation that points the power symbol's body along outward direction d."""
    b = graphics_box(sym)
    cx, cy = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2
    best, score = 0, -1e9
    for a in (0, 90, 180, 270):
        u, v = rot(cx, cy, a)
        s = u * d[0] + v * d[1]
        if s > score:
            best, score = a, s
    return best


def rot_box(b, a):
    pts = [rot(b[0], b[1], a), rot(b[2], b[3], a), rot(b[0], b[3], a), rot(b[2], b[1], a)]
    return min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts)


def label_cells(name):
    return int(math.ceil((len(name) * 1.05 + 1.0) / G))


# ------------------------------------------------------------------ placement of one block
class Part:
    def __init__(self, comp, sym, external):
        self.c, self.sym = comp, sym
        self.pins = pin_list(sym)
        self.conns = map_conns(comp, symbol_pins(sym)) if comp["conns"] or self.pins else {}
        gb = graphics_box(sym) or (0, 0, 0, 0)
        xs = [p["gx"] for p in self.pins] + [math.floor(gb[0] / G), math.ceil(gb[2] / G)]
        ys = [p["gy"] for p in self.pins] + [math.floor(gb[1] / G), math.ceil(gb[3] / G)]
        self.body = (min(xs), min(ys), max(xs), max(ys))
        ext = list(self.body)
        for p in self.pins:
            net = self.conns.get(p["number"])
            reach = STUB + (5 if net in POWER else (label_cells(net) if net and net in external else 1))
            ext[0] = min(ext[0], p["gx"] + p["dx"] * reach - 1)
            ext[2] = max(ext[2], p["gx"] + p["dx"] * reach + 1)
            ext[1] = min(ext[1], p["gy"] + p["dy"] * reach - 1)
            ext[3] = max(ext[3], p["gy"] + p["dy"] * reach + 1)
        narrow = self.body[2] - self.body[0] < 6
        if narrow:
            ext[2] = max(ext[2], self.body[2] + 2 + label_cells(max(comp["ref"], comp["value"], key=len)))
        else:
            ext[1] = min(ext[1], self.body[1] - 3)
        self.ext = tuple(ext)
        self.narrow = narrow
        self.x = self.y = 0


def layout_block(parts, max_w):
    gap_x, gap_y = 6, 7
    x = y = 0
    row_h = 0
    for p in parts:
        w = p.ext[2] - p.ext[0]
        h = p.ext[3] - p.ext[1]
        if x > 0 and x + w > max_w:
            x, y, row_h = 0, y + row_h + gap_y, 0
        p.x, p.y = x - p.ext[0], y - p.ext[1]
        x += w + gap_x
        row_h = max(row_h, h)
    return max(p.x + p.ext[2] for p in parts), max(p.y + p.ext[3] for p in parts)


# ------------------------------------------------------------------ router
class Router:
    def __init__(self, x0, y0, x1, y1):
        self.b = (x0, y0, x1, y1)
        self.hard = set()          # cells nothing may use
        self.soft = {}             # cell -> extra cost
        self.occ = {}              # cell -> list[(net, kind)] kind in H,V,P
        self.edges = {}            # net -> set(frozenset(c1,c2))
        self.tree = {}             # net -> set(cells)
        self.special = set()       # cells that must be segment end points
        self.pin_cells = set()

    def own(self, cell, net, kind):
        lst = self.occ.setdefault(cell, [])
        for i, (n, k) in enumerate(lst):
            if n == net:
                if k != kind:
                    lst[i] = (net, "P")
                return
        lst.append((net, kind))

    def add_edge(self, net, a, b):
        self.edges.setdefault(net, set()).add(frozenset((a, b)))

    def lay(self, net, cells, mark_tree=True):
        for i, c in enumerate(cells):
            if 0 < i < len(cells) - 1:
                a, b = cells[i - 1], cells[i + 1]
                kind = "H" if a[1] == b[1] == c[1] else ("V" if a[0] == b[0] == c[0] else "P")
            else:
                kind = "P"
            self.own(c, net, kind)
            if i:
                self.add_edge(net, cells[i - 1], c)
            if mark_tree:
                self.tree.setdefault(net, set()).add(c)

    def free_for(self, cell, net):
        if cell in self.hard:
            return False
        return all(n == net for n, _ in self.occ.get(cell, []))

    def route(self, net, start, goals_hint):
        tree = self.tree.get(net, set())
        targets = {c for c in tree if all(n == net for n, _ in self.occ.get(c, [])) and c not in self.hard}
        if not targets:
            return None
        tx = sorted(targets, key=lambda g: abs(g[0] - start[0]) + abs(g[1] - start[1]))[:8]
        x0, y0, x1, y1 = self.b

        occ_get, memo = self.occ.get, {}

        def h(c):
            v = memo.get(c)
            if v is None:
                v = memo[c] = min([abs(c[0] - g[0]) + abs(c[1] - g[1]) for g in tx])
            return v

        openh = [(h(start), 0, start, -1, False)]
        best = {(start, -1): 0}
        prev = {}
        while openh:
            f, gcost, cell, d, crossing = heapq.heappop(openh)
            if cell in targets and cell != start:
                path = [cell]
                key = (cell, d)
                while key in prev:
                    key = prev[key]
                    path.append(key[0])
                return path[::-1]
            if gcost > best.get((cell, d), 1e18):
                continue
            for nd, (dx, dy) in enumerate(DIRS):
                if crossing and nd != d:
                    continue
                if d >= 0 and (nd + 2) % 4 == d:
                    continue
                n = (cell[0] + dx, cell[1] + dy)
                if not (x0 <= n[0] <= x1 and y0 <= n[1] <= y1) or n in self.hard:
                    continue
                occ = self.occ.get(n, [])
                cross = False
                if occ:
                    if n in targets:
                        pass
                    elif any(o[0] == net for o in occ):
                        continue
                    elif len(occ) == 1 and ((occ[0][1] == "H" and dx == 0) or (occ[0][1] == "V" and dy == 0)):
                        cross = True
                    else:
                        continue
                cost = gcost + 1 + (4 if d >= 0 and nd != d else 0) + self.soft.get(n, 0) + (3 if cross else 0)
                for ax, ay in DIRS:
                    near = occ_get((n[0] + ax, n[1] + ay))
                    if near and (len(near) > 1 or near[0][0] != net):
                        cost += 0.6
                key = (n, nd)
                if cost < best.get(key, 1e18):
                    best[key] = cost
                    prev[key] = (cell, d)
                    heapq.heappush(openh, (cost + h(n), cost, n, nd, cross))
        return None

    def join(self, net, sources, targets):
        """Cheapest path between two separate wire groups of one net (search kernel: sch_route.c)."""
        w, h = self.b[2] + 2, self.b[3] + 2
        cls, flag, soft = bytearray(w * h), bytearray(w * h), array("f", bytes(4 * w * h))
        inside = lambda c: 0 <= c[0] < w and 0 <= c[1] < h  # noqa: E731
        for c, v in self.soft.items():
            if inside(c):
                soft[c[1] * w + c[0]] = v
        for c, occ in self.occ.items():
            if not occ or not inside(c):
                continue
            i = c[1] * w + c[0]
            if any(o[0] != net for o in occ):
                flag[i] |= 4
            if any(o[0] == net for o in occ):
                cls[i] = 4
            else:
                cls[i] = {"H": 1, "V": 2}.get(occ[0][1], 3) if len(occ) == 1 else 3
        for c in self.hard:
            if inside(c):
                cls[c[1] * w + c[0]] = 3
        for bit, group in ((1, sources), (2, targets)):
            for c in group:
                if c not in self.hard and all(o[0] == net for o in self.occ.get(c, [])):
                    flag[c[1] * w + c[0]] |= bit
        path = (ctypes.c_int32 * 20000)()
        buf = lambda b, t: ctypes.cast((ctypes.c_char * len(memoryview(b).cast("B"))).from_buffer(b), t)  # noqa: E731
        n = kernel().route(w, h, buf(cls, ctypes.c_void_p), buf(flag, ctypes.c_void_p), buf(soft, ctypes.c_void_p),
                           ctypes.c_float(6), ctypes.c_float(2), ctypes.c_float(1.5), path, 20000)
        return [(path[i] % w, path[i] // w) for i in range(n)][::-1] or None

    def commit(self, net, path):
        # path: start(stub end of new terminal) ... target(existing tree cell)
        for i, c in enumerate(path):
            if i == len(path) - 1:
                self.own(c, net, "P")                       # junction / joint
                self.special.add(c)
            elif i == 0:
                self.own(c, net, "P")
            else:
                a, b = path[i - 1], path[i + 1]
                kind = "H" if a[1] == b[1] else ("V" if a[0] == b[0] else "P")
                lst = self.occ.setdefault(c, [])
                lst.append((net, kind))
            if i:
                self.add_edge(net, path[i - 1], c)
            self.tree.setdefault(net, set()).add(c)


def trim(edges, keep):
    """Remove dangling wire ends that reach neither a pin, a power symbol nor a label."""
    edges = set(edges)
    while True:
        deg = {}
        for e in edges:
            for c in e:
                deg[c] = deg.get(c, 0) + 1
        dead = {e for e in edges if any(deg[c] == 1 and c not in keep for c in e)}
        if not dead:
            return edges
        edges -= dead


def segments(edges, special):
    adj = {}
    for e in edges:
        a, b = tuple(e)
        adj.setdefault(a, set()).add(b)
        adj.setdefault(b, set()).add(a)

    def is_break(c):
        n = adj[c]
        if len(n) != 2 or c in special:
            return True
        a, b = list(n)
        return not (a[0] == b[0] == c[0] or a[1] == b[1] == c[1])

    seen, segs = set(), []
    for start in adj:
        if not is_break(start):
            continue
        for nb in adj[start]:
            e = frozenset((start, nb))
            if e in seen:
                continue
            path = [start, nb]
            seen.add(e)
            while not is_break(path[-1]):
                nxt = [x for x in adj[path[-1]] if x != path[-2]][0]
                seen.add(frozenset((path[-1], nxt)))
                path.append(nxt)
            segs.append((path[0], path[-1]))
    # pure loops are impossible (tree), so done
    junctions = [c for c, n in adj.items() if len(n) >= 3]
    return segs, junctions


# ------------------------------------------------------------------ main
def main(outdir):
    os.makedirs(outdir, exist_ok=True)
    region_block = {r: i for i, (_, rs) in enumerate(BLOCKS) for r in rs}
    lib_syms, items, uuids = {}, [], {}

    def sym_of(lid):
        if lid not in lib_syms:
            lib_syms[lid] = resolve_symbol(lid)
        return lib_syms[lid]

    # which blocks use each net
    net_blocks = {}
    parts_by_block = {i: [] for i in range(len(BLOCKS))}
    for c in netlist.COMPONENTS:
        bi = region_block[c["region"]]
        for net in c["conns"].values():
            net_blocks.setdefault(net, set()).add(bi)
    stats = dict(wired=0, fallback=0)
    pwr_n = [0]
    ALL = Router(0, 0, 0, 0)      # whole sheet: every block's wires and obstacles, for the wires between blocks
    groups, all_labels = {}, []   # net -> one set of wire cells per block

    col_w, col_y = 560.0, [30.0, 30.0]
    for bi, (title, _) in enumerate(BLOCKS):
        comps = [c for c in netlist.COMPONENTS if region_block[c["region"]] == bi]
        external = {n for n, bs in net_blocks.items() if len(bs) > 1 or n in POWER}
        parts = [Part(c, sym_of(c["lib_id"]), external) for c in comps]
        bw, bh = layout_block(parts, int((col_w - 20) / G))
        col = 0 if col_y[0] <= col_y[1] else 1
        ox, oy = round((LEFT + col * (col_w + COL_GAP)) / G), round((col_y[col] + 10) / G)
        col_y[col] += bh * G + ROW_GAP
        items.append([Sym("text"), title, [Sym("exclude_from_sim"), Sym("no")], [Sym("at"), mmv(ox), mmv(oy - 4), 0],
                      [Sym("effects"), [Sym("font"), [Sym("size"), 2.5, 2.5], [Sym("thickness"), 0.5], [Sym("bold"), Sym("yes")]],
                       [Sym("justify"), Sym("left"), Sym("bottom")]], [Sym("uuid"), uid("title", bi)]])
        items.append([Sym("rectangle"), [Sym("start"), mmv(ox - 4), mmv(oy - 8)], [Sym("end"), mmv(ox + bw + 4), mmv(oy + bh + 4)],
                      [Sym("stroke"), [Sym("width"), 0.25], [Sym("type"), Sym("dash")], [Sym("color"), 0, 0, 132, 1]],
                      [Sym("fill"), [Sym("type"), Sym("none")]], [Sym("uuid"), uid("frame", bi)]])
        R = Router(ox - 6, oy - 6, ox + bw + 3, oy + bh + 3)
        terminals = {}       # net -> list of (stub_end_cell, pin_cell, dir)
        labels = []

        # bodies are hard obstacles; reference text is soft
        for p in parts:
            bx0, by0, bx1, by1 = p.body
            px, py = ox + p.x, oy + p.y
            ends = {(px + q["gx"], py + q["gy"]) for q in p.pins}
            for x in range(bx0, bx1 + 1):
                for y in range(by0, by1 + 1):
                    if (px + x, py + y) not in ends:
                        R.hard.add((px + x, py + y))
        # pins: no-connects, power symbols, stubs
        pgroups = {}
        for p in parts:
            px, py = ox + p.x, oy + p.y
            done_pos = {}
            for q in p.pins:
                e = (px + q["gx"], py + q["gy"])
                net = p.conns.get(q["number"])
                if e in done_pos:
                    if done_pos[e] != net and net is not None and done_pos[e] is not None:
                        raise RuntimeError(f"{p.c['ref']} stacked pins on different nets")
                    continue
                done_pos[e] = net
                if net is None:
                    if q["type"] != "no_connect" and not any(p.conns.get(o["number"]) for o in p.pins
                                                            if (px + o["gx"], py + o["gy"]) == e):
                        items.append([Sym("no_connect"), [Sym("at"), mmv(e[0]), mmv(e[1])],
                                      [Sym("uuid"), uid("nc", p.c["ref"], q["number"])]])
                    R.hard.add(e)
                    continue
                d = (q["dx"], q["dy"])
                cells = [(e[0] + d[0] * k, e[1] + d[1] * k) for k in range(STUB + 1)]
                R.lay(net, cells, mark_tree=False)
                R.pin_cells.add(e)
                R.special.update((cells[0], cells[-1]))
                if net in POWER:
                    pgroups.setdefault((net, d), []).append(cells[-1])
                    stats["wired"] += 1
                else:
                    terminals.setdefault(net, []).append((cells, d))
        # power pins: adjacent pins of one rail on the same side share one symbol
        for (net, d), ends in pgroups.items():
            axis = 1 if d[0] else 0              # coordinate that varies along the side
            line = {}
            for e in ends:
                line.setdefault((e[1 - axis], e[axis] if False else None), []).append(e)
            for key, es in line.items():
                es.sort(key=lambda c: c[axis])
                run = [es[0]]
                runs = []
                for e in es[1:]:
                    a = run[-1]
                    between = [(a[0], k) if axis else (k, a[1]) for k in range(a[axis] + 1, e[axis])]
                    ok = e[axis] - a[axis] <= (8 if axis else RAIL) and all(R.free_for(c, net) for c in between)
                    if ok:
                        run.append(e)
                    else:
                        runs.append(run)
                        run = [e]
                runs.append(run)
                for run in runs:
                    for a, b in zip(run, run[1:]):
                        cells = [(a[0], k) if axis else (k, a[1]) for k in range(a[axis], b[axis] + 1)]
                        R.lay(net, cells, mark_tree=False)
                    # symbol at the end of the run that points "outward" for readability
                    place_power(items, R, net, run[0] if (d[1] < 0 or d[0] < 0) else run[-1], d, sym_of, pwr_n, uuids)
        # route signal nets, shortest span first
        order = sorted(terminals, key=lambda n: (len(terminals[n]) == 1,
                                                 span([t[0][-1] for t in terminals[n]])))
        for net in order:
            ts = terminals[net]
            first = ts[0]
            for c in first[0][1:]:
                R.tree.setdefault(net, set()).add(c)
            pending = sorted(ts[1:], key=lambda t: abs(t[0][-1][0] - first[0][-1][0]) + abs(t[0][-1][1] - first[0][-1][1]))
            failed = []
            for cells, d in pending:
                path = R.route(net, cells[-1], [t[0][-1] for t in ts])
                if path is None:
                    failed.append((cells, d))
                    continue
                for c in cells[1:]:
                    R.tree[net].add(c)
                R.commit(net, path)
                stats["wired"] += 1
            stats["fallback"] += len(failed)
            labels.append((net, first[0][-1], first[1]))   # every signal net carries its name once per block
            for cells, d in failed:
                labels.append((net, cells[-1], d))
        # hand the finished block over to the sheet-level router
        ALL.hard |= R.hard
        ALL.occ.update(R.occ)
        ALL.special |= R.special
        ALL.pin_cells |= R.pin_cells
        for net, es in R.edges.items():
            ALL.edges.setdefault(net, set()).update(es)
        for net, cells in R.tree.items():
            groups.setdefault(net, []).append(set(cells))
        all_labels += labels
        for x in range(ox - 4, ox + bw + 5):                   # prefer the channels to crossing a block
            for y in range(oy - 8, oy + bh + 5):
                ALL.soft[(x, y)] = ALL.soft.get((x, y), 0) + 1
        for x in range(ox - 1, ox + int(len(title) * 2.6 / G) + 2):
            for y in range(oy - 7, oy - 3):
                ALL.hard.add((x, y))
        for net, cell, d in labels:                            # keep names readable
            for k in range(1, label_cells(net) + 1):
                for s in (0, -1):
                    c = (cell[0] + d[0] * k + (s if d[1] else 0), cell[1] + d[1] * k + (s if d[0] else 0))
                    ALL.soft[c] = ALL.soft.get(c, 0) + 6
        for p in parts:
            px, py = ox + p.x, oy + p.y
            if p.narrow:
                x0, ym = px + p.body[2] + 2, py + (p.body[1] + p.body[3]) // 2
                n = label_cells(max(p.c["ref"], p.c["value"], key=len))
                txt = [(x, y) for x in range(x0, x0 + n) for y in range(ym - 2, ym + 3)]
            else:
                yt = py + (p.ext[1] + 1 if any(q["dy"] < 0 for q in p.pins) else p.body[1] - 2)
                n = label_cells(p.c["ref"] + "    " + p.c["value"])
                txt = [(x, y) for x in range(px + p.body[0], px + p.body[0] + n) for y in (yt - 1, yt, yt + 1)]
            for c in txt:
                ALL.soft[c] = ALL.soft.get(c, 0) + 6
        # symbols
        for p in parts:
            emit_symbol(items, p, ox + p.x, oy + p.y, uuids)

    # signals that continue in another block: real wires through the channels
    ALL.b = (12, 12, round((2 * col_w + COL_GAP + LEFT + 5) / G), round(max(col_y) / G) - 14)
    todo = [n for n, gs in groups.items() if len(gs) > 1]

    def dist(a, b):
        return min(abs(p[0] - q[0]) + abs(p[1] - q[1]) for p in sorted(a)[::4] for q in sorted(b)[::4])

    open_nets, joined = [], 0
    for net in sorted(todo, key=lambda n: (dist(*groups[n][:2]), n)):
        gs = groups[net]
        base, rest = gs[0], gs[1:]
        while rest:
            rest.sort(key=lambda g: dist(base, g))
            path = ALL.join(net, rest[0], base)
            if path is None:
                open_nets.append(net)
                rest.pop(0)
                continue
            ALL.special.add(path[0])
            ALL.commit(net, path)
            base = base | rest.pop(0) | set(path)
            joined += 1
    print(f"wires between blocks: {joined}, still joined by label only: {open_nets}")

    # emit wires + junctions
    keep = set(ALL.pin_cells) | {cell for _, cell, _ in all_labels}
    for net, es in ALL.edges.items():
        es = trim(es, keep)
        segs, juncs = segments(es, ALL.special)
        for a, b in segs:
            items.append([Sym("wire"), [Sym("pts"), [Sym("xy"), mmv(a[0]), mmv(a[1])], [Sym("xy"), mmv(b[0]), mmv(b[1])]],
                          [Sym("stroke"), [Sym("width"), 0], [Sym("type"), Sym("default")]],
                          [Sym("uuid"), uid("w", net, a, b)]])
        for j in juncs:
            items.append([Sym("junction"), [Sym("at"), mmv(j[0]), mmv(j[1])], [Sym("diameter"), 0],
                          [Sym("color"), 0, 0, 0, 0], [Sym("uuid"), uid("j", net, j)]])
    for net, cell, d in all_labels:
        ang = {(1, 0): 0, (-1, 0): 180, (0, -1): 90, (0, 1): 270}[d]
        just = [Sym("justify"), Sym("left" if ang in (0, 90) else "right"), Sym("bottom")]
        items.append([Sym("label"), net, [Sym("at"), mmv(cell[0]), mmv(cell[1]), ang], [Sym("effects"), FONT, just],
                      [Sym("uuid"), uid("lbl", net, cell)]])

    # power flags
    oy = round(max(col_y) / G)
    ox = round(LEFT / G)
    items.append([Sym("text"), "POWER FLAGS (mark rails driven through passives / connectors, for ERC)",
                  [Sym("exclude_from_sim"), Sym("no")], [Sym("at"), mmv(ox), mmv(oy - 4), 0],
                  [Sym("effects"), [Sym("font"), [Sym("size"), 2.5, 2.5], [Sym("bold"), Sym("yes")]],
                   [Sym("justify"), Sym("left"), Sym("bottom")]], [Sym("uuid"), uid("title", "flags")]])
    for i, net in enumerate(netlist.PWR_FLAGS):
        x, y = ox + 4 + i * 16, oy + 8
        R = Router(0, 0, 0, 0)
        gnd = "GND" in POWER[net] or "GND" in net
        d_sym, d_flag = ((0, 1), (0, -1)) if gnd else ((0, -1), (0, 1))
        place_power(items, R, net, (x, y), d_sym, sym_of, pwr_n, uuids)
        fy = y + 3 * d_flag[1]
        items.append([Sym("wire"), [Sym("pts"), [Sym("xy"), mmv(x), mmv(y)], [Sym("xy"), mmv(x), mmv(fy)]],
                      [Sym("stroke"), [Sym("width"), 0], [Sym("type"), Sym("default")]], [Sym("uuid"), uid("fw", net)]])
        fsym = sym_of("power:PWR_FLAG")
        a = power_rotation(fsym, d_flag)
        ref = f"#FLG{i + 1:02d}"
        items.append(instance("power:PWR_FLAG", ref, "PWR_FLAG", "", "", (mmv(x), mmv(fy)), a,
                              fsym, uuids, hide_ref=True, bom=False))
    page_w = 2 * col_w + COL_GAP + LEFT + 20
    page_h = max(col_y) + 40
    sch = [Sym("kicad_sch"), [Sym("version"), 20231120], [Sym("generator"), "eeschema"],
           [Sym("generator_version"), "8.0"], [Sym("uuid"), ROOT_UUID],
           [Sym("paper"), "User", page_w, round(page_h, 1)],
           [Sym("title_block"), [Sym("title"), "JCB-1  1-Axis Robotic Joint Controller"], [Sym("date"), "2026-12-19"],
            [Sym("rev"), "C"], [Sym("comment"), 1, "Academic prototype - architecture inspired by da Vinci 5 (public info only)"],
            [Sym("comment"), 2, "Generated from tools/netlist.py - not for clinical use"]],
           [Sym("lib_symbols")] + list(lib_syms.values())]
    sch += items
    sch.append([Sym("sheet_instances"), [Sym("path"), "/", [Sym("page"), "1"]]])
    with open(os.path.join(outdir, PROJECT + ".kicad_sch"), "w", encoding="utf-8") as f:
        f.write(dump(sch) + "\n")
    lib = [Sym("kicad_symbol_lib"), [Sym("version"), 20231120], [Sym("generator"), "jcb_gen"]]
    lib += [make_custom(n) for n in CUSTOM]
    with open(os.path.join(outdir, "JCB.kicad_sym"), "w", encoding="utf-8") as f:
        f.write(dump(lib) + "\n")
    with open(os.path.join(outdir, "sym-lib-table"), "w", encoding="utf-8") as f:
        f.write('(sym_lib_table\n  (version 7)\n  (lib (name "JCB")(type "KiCad")(uri "${KIPRJMOD}/JCB.kicad_sym")(options "")(descr "JCB-1 custom symbols"))\n)\n')
    with open(os.path.join(outdir, "symbol_uuids.json"), "w") as f:
        json.dump(uuids, f, indent=1)
    print(f"page {page_w:.0f} x {page_h:.0f} mm; pin connections wired: {stats['wired']}, "
          f"fell back to labels: {stats['fallback']}")


def span(cells):
    xs = [c[0] for c in cells]
    ys = [c[1] for c in cells]
    return max(xs) - min(xs) + max(ys) - min(ys)


def place_power(items, R, net, cell, d, sym_of, pwr_n, uuids):
    lid = POWER[net]
    sym = sym_of(lid)
    R.pin_cells.add(cell)          # power-symbol pin: a valid wire end
    a = power_rotation(sym, d)
    b = rot_box(graphics_box(sym), a)
    for x in range(math.floor(b[0] / G), math.ceil(b[2] / G) + 1):
        for y in range(math.floor(b[1] / G), math.ceil(b[3] / G) + 1):
            c = (cell[0] + x, cell[1] + y)
            if c != cell:
                R.hard.add(c)
    pwr_n[0] += 1
    reach = max(abs(b[0]), abs(b[2])) if d[0] else max(abs(b[1]), abs(b[3]))
    vx = cell[0] * G + d[0] * (reach + 1.3)
    vy = cell[1] * G + d[1] * (reach + 1.3)
    just = "left" if d[0] > 0 else ("right" if d[0] < 0 else None)
    items.append(instance(lid, f"#PWR{pwr_n[0]:03d}", net, "", "", (mmv(cell[0]), mmv(cell[1])), a, sym, uuids,
                          hide_ref=True, bom=False, val_at=(round(vx, 3), round(vy, 3)), just=just))


def instance(lid, ref, value, fp, mpn, at, a, sym, uuids, hide_ref=False, bom=True, dnp=False,
             ref_at=None, val_at=None, just=None):
    su = uid("sym", ref)
    uuids[ref] = su
    props = []
    for k, v, pos, hide in (("Reference", ref, ref_at or at, hide_ref), ("Value", value, val_at or at, False),
                            ("Footprint", fp, at, True), ("Datasheet", "", at, True), ("MPN", mpn, at, True)):
        eff = [Sym("effects"), FONT] + ([[Sym("justify"), Sym(just)]] if just and k in ("Reference", "Value") else [])
        if hide:
            eff.append([Sym("hide"), Sym("yes")])
        if not ref.startswith("#") or k in ("Reference", "Value"):
            props.append([Sym("property"), k, v, [Sym("at"), pos[0], pos[1], 0], eff])
    s = [Sym("symbol"), [Sym("lib_id"), lid], [Sym("at"), at[0], at[1], a], [Sym("unit"), 1],
         [Sym("exclude_from_sim"), Sym("no")], [Sym("in_bom"), Sym("yes" if bom else "no")],
         [Sym("on_board"), Sym("no" if ref.startswith("#") else "yes")], [Sym("dnp"), Sym("yes" if dnp else "no")],
         [Sym("uuid"), su]] + props
    for p in symbol_pins(sym):
        s.append([Sym("pin"), p["number"], [Sym("uuid"), uid("pin", ref, p["number"])]])
    s.append([Sym("instances"), [Sym("project"), PROJECT,
                                 [Sym("path"), "/" + ROOT_UUID, [Sym("reference"), ref], [Sym("unit"), 1]]]])
    return s


def emit_symbol(items, p, px, py, uuids):
    c = p.c
    bx0, by0, bx1, by1 = p.body
    if p.narrow:
        rx, ry = mmv(px + bx1 + 2), mmv(py + (by0 + by1) // 2 - 1)
        vx, vy = rx, mmv(py + (by0 + by1) // 2 + 1)
        just = "left"
    else:
        top_pins = any(q["dy"] < 0 for q in p.pins)
        rx, ry = mmv(px + bx0), mmv(py + (p.ext[1] + 1 if top_pins else by0 - 2))
        vx, vy = mmv(px + bx0), mmv(py + by1 + 2)
        just = "left"
    if not p.narrow:
        # value under the body may collide with bottom pins: put it next to the reference instead
        vx, vy = mmv(px + bx0 + len(c["ref"]) + 3), ry
    items.append(instance(c["lib_id"], c["ref"], c["value"], c["footprint"], c["mpn"], (mmv(px), mmv(py)), 0, p.sym,
                          uuids, bom=c["ref"] not in NO_BOM, dnp=c["dnp"], ref_at=(rx, ry), val_at=(vx, vy), just=just))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ".")
