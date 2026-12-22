"""Remove dangling copper left by rip-ups (run with KiCad's Python): python prune_dangling.py <board>

Uses KiCad's own connectivity test: a track with an end that touches nothing, or a via joined to
nothing, is removed; repeated until none is left. Never touches zones or pads.
"""
import sys

import pcbnew


def main(path):
    b = pcbnew.LoadBoard(path)
    grave, total = [], 0
    while True:
        b.BuildConnectivity()
        cn = b.GetConnectivity()
        dead = []
        for t in b.GetTracks():
            if cn.TestTrackEndpointDangling(t, False):      # tracks and vias alike (vias in a zone of their net count as joined)
                dead.append(t)
        if not dead:
            break
        for t in dead:
            b.Remove(t)
            grave.append(t)
        total += len(dead)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    b.Save(path)
    print(f"removed {total} dangling items")


if __name__ == "__main__":
    main(sys.argv[1])
