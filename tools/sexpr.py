"""Minimal KiCad S-expression reader/writer and symbol-library helpers."""
import os
import re

KICAD_SHARE = os.environ.get("KICAD_SHARE", r"C:\Program Files\KiCad\10.0\share\kicad")
SYM_DIR = os.path.join(KICAD_SHARE, "symbols")
FP_DIR = os.path.join(KICAD_SHARE, "footprints")

_TOKEN = re.compile(r'\s*(\(|\)|"(?:[^"\\]|\\.)*"|[^\s()"]+)')


class Sym(str):
    """Unquoted atom."""


def parse(text):
    pos, stack, cur = 0, [], []
    n = len(text)
    while pos < n:
        m = _TOKEN.match(text, pos)
        if not m:
            break
        tok = m.group(1)
        pos = m.end()
        if tok == "(":
            stack.append(cur)
            cur = []
        elif tok == ")":
            done = cur
            cur = stack.pop()
            cur.append(done)
        elif tok.startswith('"'):
            cur.append(tok[1:-1].replace('\\"', '"').replace("\\\\", "\\"))
        else:
            cur.append(Sym(tok))
    return cur[0] if len(cur) == 1 else cur


def q(s):
    return '"' + str(s).replace("\\", "\\\\").replace('"', '\\"') + '"'


def dump(node, indent=0):
    if not isinstance(node, list):
        if isinstance(node, Sym):
            return str(node)
        if isinstance(node, (int, float)):
            return fmt(node)
        return q(node)
    simple = all(not isinstance(x, list) for x in node)
    if simple or len(node) <= 3 and all(not isinstance(x, list) or len(x) < 4 for x in node):
        return "(" + " ".join(dump(x) for x in node) + ")"
    pad = "  " * (indent + 1)
    head = [dump(x) for x in node if not isinstance(x, list)]
    out = "(" + " ".join(head)
    for x in node:
        if isinstance(x, list):
            out += "\n" + pad + dump(x, indent + 1)
    return out + ")"


def fmt(v):
    if isinstance(v, int):
        return str(v)
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def find(node, key):
    return [x for x in node if isinstance(x, list) and x and x[0] == key]


def first(node, key):
    r = find(node, key)
    return r[0] if r else None


_lib_cache = {}


def load_lib(lib):
    if lib not in _lib_cache:
        with open(os.path.join(SYM_DIR, lib + ".kicad_sym"), encoding="utf-8") as f:
            tree = parse(f.read())
        _lib_cache[lib] = {s[1]: s for s in find(tree, "symbol")}
    return _lib_cache[lib]


def get_symbol(lib_id):
    """Return a flattened symbol S-expr (extends resolved), renamed to lib_id."""
    import copy
    lib, name = lib_id.split(":", 1)
    syms = load_lib(lib)
    s = copy.deepcopy(syms[name])
    ext = first(s, "extends")
    if ext:
        parent = get_symbol(lib + ":" + ext[1])  # resolves chains
        parent[1] = ext[1]
        # take parent's graphics/pins, child's properties
        child_props = {p[1]: p for p in find(s, "property")}
        new = [Sym("symbol"), name]
        for item in parent[2:]:
            if isinstance(item, list) and item[0] == "property" and item[1] in child_props:
                new.append(child_props.pop(item[1]))
            elif isinstance(item, list) and item[0] == "symbol":
                item[1] = item[1].replace(ext[1], name, 1)
                new.append(item)
            else:
                new.append(item)
        for p in child_props.values():
            new.append(p)
        s = new
    s[1] = lib_id
    return s


def symbol_pins(sym):
    """Yield dicts: number, name, x, y, angle, unit, type (pins of units 0 and 1, body style 1)."""
    pins = []
    for sub in find(sym, "symbol"):
        m = re.search(r"_(\d+)_(\d+)$", sub[1])
        unit, style = (int(m.group(1)), int(m.group(2))) if m else (0, 1)
        if style not in (0, 1):
            continue
        for p in find(sub, "pin"):
            at = first(p, "at")
            name = first(p, "name")
            num = first(p, "number")
            pins.append(dict(number=str(num[1]), name=str(name[1]), x=float(at[1]), y=float(at[2]),
                             angle=float(at[3]) if len(at) > 3 else 0.0, unit=unit, type=str(p[1]),
                             hidden=any(isinstance(t, Sym) and t == "hide" for t in p) or
                             any(isinstance(t, list) and t[:1] == ["hide"] and t[1:] == ["yes"] for t in p)))
    return pins
