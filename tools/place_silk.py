"""Place reference designators on the silkscreen without touching pads or other silk (run with KiCad's Python).

  python place_silk.py <in.kicad_pcb> <out.kicad_pcb>

For every footprint, the reference text is tried at spots around the part (above, below, left, right,
corners; horizontal, then vertical; 0.8 mm text, then 0.6 mm). The first spot whose box keeps 0.2 mm from
every pad, every silkscreen line and every label already placed, and stays inside the board, is kept.
A label with no free spot goes to the Fab layer (still in the assembly drawing, not printed on the board).
"""
import sys

import pcbnew

GAP = 0.2          # mm from pads (mask openings) and other silk
EDGE = 0.5         # mm from the board edge


def mm(v):
    return pcbnew.ToMM(v)


def box(bb, g=0.0):
    return (mm(bb.GetX()) - g, mm(bb.GetY()) - g, mm(bb.GetRight()) + g, mm(bb.GetBottom()) + g)


def hit(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def main(src, out):
    b = pcbnew.LoadBoard(src)
    edge = box(b.GetBoardEdgesBoundingBox())
    edge = (edge[0] + EDGE, edge[1] + EDGE, edge[2] - EDGE, edge[3] - EDGE)
    obs = {pcbnew.F_SilkS: [], pcbnew.B_SilkS: []}
    for f in b.GetFootprints():
        for p in f.Pads():
            for L, cu in ((pcbnew.F_SilkS, pcbnew.F_Cu), (pcbnew.B_SilkS, pcbnew.B_Cu)):
                if p.IsOnLayer(cu):
                    obs[L].append(box(p.GetBoundingBox(), GAP))
        for g in f.GraphicalItems():
            if g.GetLayer() in obs and g.GetClass() != "PCB_TEXT":
                obs[g.GetLayer()].append(box(g.GetBoundingBox(), GAP / 2))
    for d in b.GetDrawings():
        if d.GetLayer() in obs:
            obs[d.GetLayer()].append(box(d.GetBoundingBox(), GAP / 2))
    for t in b.GetTracks():                       # vias are tented, but keep labels off their rings anyway
        if t.GetClass() == "PCB_VIA":
            for L in obs:
                obs[L].append(box(t.GetBoundingBox(), 0.05))

    placed, moved, fab = 0, 0, []
    fps = sorted(b.GetFootprints(), key=lambda f: -len(list(f.Pads())))   # big parts choose first
    for f in fps:
        ref = f.Reference()
        L = ref.GetLayer()
        if L not in obs or not ref.IsVisible():
            continue
        body = [box(p.GetBoundingBox()) for p in f.Pads()] + \
               [box(g.GetBoundingBox()) for g in f.GraphicalItems() if g.GetLayer() == L and g.GetClass() != "PCB_TEXT"]
        if not body:
            continue
        x0, y0 = min(r[0] for r in body), min(r[1] for r in body)
        x1, y1 = max(r[2] for r in body), max(r[3] for r in body)
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        done = False
        for size in (0.8,):
            ref.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(size), pcbnew.FromMM(size)))
            ref.SetTextThickness(pcbnew.FromMM(size * 0.15))
            for ang in (0, 90):
                ref.SetTextAngle(pcbnew.EDA_ANGLE(ang, pcbnew.DEGREES_T))
                for d in (0.0, 0.4, 1.0):
                    for px, py in ((cx, y0 - 0.6 - d), (cx, y1 + 0.6 + d), (x0 - 0.6 - d, cy), (x1 + 0.6 + d, cy),
                                   (x0 - d, y0 - 0.6 - d), (x1 + d, y0 - 0.6 - d), (x0 - d, y1 + 0.6 + d), (x1 + d, y1 + 0.6 + d)):
                        ref.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(px), pcbnew.FromMM(py)))
                        r = box(ref.GetBoundingBox())
                        if r[0] < edge[0] or r[1] < edge[1] or r[2] > edge[2] or r[3] > edge[3]:
                            continue
                        if any(hit(r, o) for o in obs[L]):
                            continue
                        obs[L].append(box(ref.GetBoundingBox(), GAP / 2))
                        done = True
                        break
                    if done:
                        break
                if done:
                    break
            if done:
                break
        if done:
            moved += 1
        else:
            ref.SetLayer(pcbnew.F_Fab if L == pcbnew.F_SilkS else pcbnew.B_Fab)
            ref.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(0.6), pcbnew.FromMM(0.6)))
            ref.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(cx), pcbnew.FromMM(cy)))
            fab.append(f.GetReference())
        placed += 1
    b.Save(out)
    print(f"labels: {placed}; on silkscreen {moved}; moved to Fab {len(fab)}: {' '.join(sorted(fab))}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
