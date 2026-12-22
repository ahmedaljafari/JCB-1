"""Route the input path of JCB-1 (run with KiCad's Python, after gen_pcb.py and route_power.py):

    J1 (VIN) -> D1 TVS -> RSNS1 2 mOhm sense resistor -> Q7 hot-swap FET -> VBUS (In3 plane, C1/C2, inverter)

High current goes through copper pours on F.Cu and B.Cu joined by 0.8/0.4 mm via arrays. The LM5069 (U2)
gets Kelvin sense lines from the inner edges of RSNS1's pads, and its small parts (UVLO/OVLO dividers,
timer cap, power-limit resistor, PGOOD pull-up, gate resistor) are routed by the maze router from
route_power.py, using In2 / B.Cu to cross where needed.
Usage: python route_input.py <project dir>
"""
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from route_power import (BOT, F, GRID, PVIA_D, PVIA_DRILL, Board, Router, cells_in,  # noqa: E402
                         net_class)

BOX = (1.0, 1.0, 36.0, 37.0)          # input-path area, left of the inverter


class InputRouter(Router):
    BOX = BOX

    def width(self, net, x, y):
        if net_class(net) == "POWER":
            return 0.2                     # sense / bias taps of VIN, VSNS, VBUS, PGND (DRU "Sense taps")
        if net.lstrip("/").startswith("HS_GATE"):
            return 0.3                     # gate drive class minimum
        return 0.25


def pour(B, net, layer, pts, rects):
    """Zone on `layer`, plus its rectangles as router obstacles (so other nets keep their clearance)."""
    B.zone(net, layer, pts, 1)
    for r in rects:
        B.add_obs(("rect", r), layer, net, "pour")


def pad_box(B, ref, num):
    bb = B.pad(ref, num).GetBoundingBox()
    return (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()))


def main(projdir):
    pcb_path = os.path.join(projdir, "JCB-1.kicad_pcb")
    B = Board(pcb_path)

    # ---------------------------------------------------------------- pours (F.Cu and B.Cu)
    vin = [(7.5, 19.6), (12.6, 19.6), (12.6, 14.0), (16.3, 14.0), (16.3, 18.9), (15.2, 18.9), (15.2, 23.0), (7.5, 23.0)]
    vin_r = [(7.5, 19.6, 15.2, 23.0), (12.6, 14.0, 16.3, 18.9)]
    pgnd = [(7.5, 6.4), (16.6, 6.4), (16.6, 10.0), (11.0, 10.0), (11.0, 19.0), (7.5, 19.0)]
    pgnd_r = [(7.5, 6.4, 16.6, 10.0), (7.5, 6.4, 11.0, 19.0)]
    vsns_r = (21.0, 18.9, 28.4, 23.1)
    vbus_r = (29.3, 19.95, 35.6, 23.6)
    rect = lambda r: [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]
    for layer in (F, BOT):
        pour(B, "VIN", layer, vin, vin_r)                 # J1 pin 1 -> TVS + sense resistor
        pour(B, "PGND", layer, pgnd, pgnd_r)              # J1 pin 2 + TVS return
        pour(B, "VSNS", layer, rect(vsns_r), [vsns_r])    # sense resistor -> Q7 drain
        pour(B, "VBUS", layer, rect(vbus_r), [vbus_r])    # Q7 source -> In3 VBUS plane

    # ---------------------------------------------------------------- via arrays
    for x in (11.4, 12.6, 13.8):                          # VIN top <-> bottom
        for y in (20.4, 21.5, 22.5):
            B.via(x, y, "VIN", PVIA_D, PVIA_DRILL)
    for x in (13.3, 15.0):
        for y in (16.0, 17.6):
            B.via(x, y, "VIN", PVIA_D, PVIA_DRILL)
    for x in (8.3, 10.0):                                 # PGND -> In1/In4 planes
        for y in (7.4, 9.0, 10.6, 12.2, 13.8, 15.4):
            B.via(x, y, "PGND", PVIA_D, PVIA_DRILL)
    for y in (7.4, 8.8):
        B.via(11.9, y, "PGND", PVIA_D, PVIA_DRILL)
    for x in (24.6, 25.95, 27.3):                         # Q7 drain (via-in-pad: fill and cap)
        for y in (19.8, 21.0, 22.2):
            B.via(x, y, "VSNS", PVIA_D, PVIA_DRILL)
    for y in (19.8, 21.0, 22.2):
        B.via(22.3, y, "VSNS", PVIA_D, PVIA_DRILL)
    for x in (31.2, 32.4, 33.6, 34.8):                    # Q7 source -> In3 VBUS plane
        for y in (20.7, 21.8, 22.9):
            B.via(x, y, "VBUS", PVIA_D, PVIA_DRILL)

    # ---------------------------------------------------------------- fixed short links
    # Kelvin sense from the inner edges of RSNS1's pads to U2 SENSE (pin 1) and VIN (pin 2)
    B.track([(15.5, 22.5), (15.5, 25.0), B.padxy("U2", 2)], 0.2, "VIN")
    B.track([(20.5, 22.5), (20.5, 23.8), (16.9, 23.8), (16.9, B.padxy("U2", 1)[1])], 0.2, "VSNS")
    # gate resistor R4 -> Q7 gate
    gx, gy = B.padxy("Q7", 4)
    B.track([B.padxy("R4", 2), (gx, B.padxy("R4", 2)[1] + 0.6), (gx, gy)], 0.3, "HS_GATE_F")

    # ---------------------------------------------------------------- routed connections
    R = InputRouter(B)
    win = [BOX]
    tasks = [   # (net, start pad, goal pad or "VIA")
        ("HS_TIMER", ("U2", 6), ("C9", 1)),
        ("HS_PWR", ("U2", 7), ("R9", 1)),
        ("PGOOD", ("U2", 8), ("R10", 1)),
        ("HS_GATE", ("U2", 10), ("R4", 1)),
        ("VBUS", ("U2", 9), "VIA"),
        ("HS_UVLO", ("U2", 3), ("R5", 2)),
        ("HS_OVLO", ("U2", 4), ("R7", 2)),
        ("HS_UVLO", ("R6", 1), ("R5", 2)),
        ("HS_OVLO", ("R8", 1), ("R7", 2)),
        ("PGND", ("U2", 5), "VIA"),
        ("PGND", ("C10", 2), "VIA"),
        ("PGND", ("R6", 2), "VIA"),
        ("PGND", ("R8", 2), "VIA"),
        ("PGND", ("R9", 2), "VIA"),
        ("PGND", ("C9", 2), "VIA"),
        ("VIN", ("R5", 1), "VINPOUR"),
        ("VIN", ("R7", 1), ("R5", 1)),
    ]
    done, failed = 0, []
    for net, start, goal in tasks:
        if goal == "VIA":
            path = R.route(net, start, set(), F, win, any_via_goal=True)
            end = None
        elif goal == "VINPOUR":
            path = R.route(net, start, cells_in(*vin_r[0]), F, win)
            end = None
        else:
            path = R.route(net, start, cells_in(*pad_box(B, *goal)), F, win)
            end = B.padxy(*goal)
        if path is None:
            failed.append((net, start))
            continue
        R.commit(net, path, B.padxy(*start), end)
        done += 1

    pcbnew.ZONE_FILLER(B.b).Fill(B.b.Zones())
    B.b.Save(pcb_path)
    print(f"input path: routed {done} connections; failed: {failed}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "."))
