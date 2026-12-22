"""Replace the copper of the movable signal nets with Freerouting's (run with KiCad's Python).

  python swap_ses.py <board.kicad_pcb> <session.ses> <movable_nets.txt> <out.kicad_pcb>

For a Freerouting run where the ordinary signal nets were left movable (type route) and power,
gate, Kelvin, supply and isolation copper was protected: every track and via of a movable net is
taken from the session, everything else stays exactly as on the input board. The output is only
written if it leaves fewer nets open than the input.
"""
import sys

import pcbnew

from merge_ses import open_nets


def main(src, ses, movable_path, out):
    movable = {n for n in open(movable_path).read().split("\n") if n}
    base = pcbnew.LoadBoard(src)
    before = open_nets(base)
    scratch = pcbnew.LoadBoard(src)
    if not pcbnew.ImportSpecctraSES(scratch, ses):
        raise SystemExit("SES import failed")
    for t in list(base.GetTracks()):
        if t.GetNetname() in movable:
            base.Remove(t)
    n = 0
    for t in scratch.GetTracks():
        if t.GetNetname() not in movable:
            continue
        net = base.FindNet(t.GetNetname())
        if t.GetClass() == "PCB_VIA":
            c = pcbnew.PCB_VIA(base)
            c.SetPosition(t.GetPosition())
            c.SetWidth(t.GetWidth(pcbnew.F_Cu))
            c.SetDrill(t.GetDrillValue())
        else:
            c = pcbnew.PCB_TRACK(base)
            c.SetStart(t.GetStart())
            c.SetEnd(t.GetEnd())
            c.SetWidth(t.GetWidth())
            c.SetLayer(t.GetLayer())
        c.SetNet(net)
        base.Add(c)
        n += 1
    pcbnew.ZONE_FILLER(base).Fill(base.Zones())
    base.Save(out + ".tmp.kicad_pcb")
    after = open_nets(pcbnew.LoadBoard(out + ".tmp.kicad_pcb"))
    print(f"copied {n} tracks/vias; open nets before {len(before)}, after {len(after)}")
    print("newly open:", sorted(after - before), "| closed:", sorted(before - after))
    if len(after) < len(before):
        base.Save(out)
        print("written", out)


if __name__ == "__main__":
    main(*sys.argv[1:5])
