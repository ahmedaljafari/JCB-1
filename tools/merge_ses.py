"""Add Freerouting's new copper for the still-open signal nets to the board (run with KiCad's Python).

  python merge_ses.py <board.kicad_pcb> <session.ses> <out.kicad_pcb>

The session is imported into a scratch copy of the board (KiCad's SES import replaces all wiring).
Only tracks and vias that are new and belong to nets that are open on the input board are copied
back, so every other net keeps its copper exactly as it was and the result can only gain connections.
"""
import sys

import pcbnew


def open_nets(board):
    """Signal nets whose pads are still split into more than one copper island."""
    board.BuildConnectivity()
    cn = board.GetConnectivity()
    split = set()
    pads = {}
    for f in board.GetFootprints():
        for p in f.Pads():
            if p.GetNetCode() > 0:
                pads.setdefault(p.GetNetname(), []).append(p)
    for net, ps in pads.items():
        if len(ps) < 2:
            continue
        seen, stack = set(), [ps[0]]
        while stack:
            it = stack.pop()
            for q in cn.GetConnectedItems(it):
                k = q.m_Uuid.AsString()
                if k in seen or q.GetNetname() != net:
                    continue
                seen.add(k)
                stack.append(q)
        if any(p.m_Uuid.AsString() not in seen and p is not ps[0] for p in ps[1:]):
            split.add(net)
    return split


def key(t):
    if t.GetClass() == "PCB_VIA":
        return ("V", t.GetNetname(), t.GetPosition().x, t.GetPosition().y)
    a, b = sorted([(t.GetStart().x, t.GetStart().y), (t.GetEnd().x, t.GetEnd().y)])
    return ("T", t.GetNetname(), t.GetLayer(), a, b, t.GetWidth())


def main(src, ses, out):
    base = pcbnew.LoadBoard(src)
    nets = open_nets(base)
    print("open nets on the input board:", len(nets))
    have = {key(t) for t in base.GetTracks()}
    scratch = pcbnew.LoadBoard(src)
    if not pcbnew.ImportSpecctraSES(scratch, ses):
        raise SystemExit("SES import failed")
    added = 0
    for t in scratch.GetTracks():
        if t.GetNetname() not in nets or key(t) in have:
            continue
        n = base.FindNet(t.GetNetname())
        if t.GetClass() == "PCB_VIA":
            v = pcbnew.PCB_VIA(base)
            v.SetPosition(t.GetPosition())
            v.SetWidth(t.GetWidth(pcbnew.F_Cu))
            v.SetDrill(t.GetDrillValue())
            v.SetNet(n)
            base.Add(v)
        else:
            c = pcbnew.PCB_TRACK(base)
            c.SetStart(t.GetStart())
            c.SetEnd(t.GetEnd())
            c.SetWidth(t.GetWidth())
            c.SetLayer(t.GetLayer())
            c.SetNet(n)
            base.Add(c)
        added += 1
    pcbnew.ZONE_FILLER(base).Fill(base.Zones())
    base.Save(out)
    print(f"added {added} tracks/vias on open nets; open nets now: {len(open_nets(pcbnew.LoadBoard(out)))}")


if __name__ == "__main__":
    main(*sys.argv[1:4])
