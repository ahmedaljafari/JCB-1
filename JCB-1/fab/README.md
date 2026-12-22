# JCB-1 fabrication outputs

All connections are routed. Before you order, a person should still review the board: no one has built or tested it yet.
Order 1–2 assembled boards first, not a batch.

This is an academic / prototype board inspired by surgical-robot joint drives. It is not a medical device
and has had no design review or bring-up testing.

## Board

- 120 × 90 mm, 6 layers, 1.6 mm, 2 oz outer copper (as in the stackup of `JCB-1.kicad_pcb`).
- Minimum track / space 0.15 / 0.15 mm; smallest via 0.45 mm with a 0.2 mm drill.
- Vias in the FET drain pads (Q1–Q7, Q9, Q11, Q12) are via-in-pad: order **filled and capped** (IPC-4761 type VII),
  or move them out of the pads.
- J1 overhangs the left board edge by 0.8 mm (terminal block front face), which is intended.

- H5 and H6 (M3) hold an aluminium cooling plate under the power stage. It needs an **insulating** thermal pad (the bottom copper
  is live) and a cut-out around the J2 pins: see `mechanical/`. Without it, run only at a few amps.

## Check before ordering

- Land pattern of C1, C2, C74–C79 (Panasonic EEH-ZA1K470P, 10 × 10.2 mm) and their ripple derating at 40 kHz.
- Stock and lifecycle of every part marked `N` in the project's `BOM.csv`.
- MKDS 3 order numbers and ratings (below).

## Files

| File | Content |
|---|---|
| `gerber/` | Gerbers for all copper, mask, paste, silk and edge layers, job file, PTH/NPTH Excellon drills and drill maps |
| `JCB-1_gerbers.zip` | The same, zipped for upload |
| `JCB-1_bom.csv` | BOM grouped by value, footprint and MPN |
| `JCB-1_pos.csv` | Pick-and-place, both sides, mm, DNP parts excluded |
| `JCB-1_assembly_top.pdf`, `JCB-1_assembly_bottom.pdf` | Assembly drawings from F.Fab / B.Fab (bottom mirrored); reference labels that had no room on the silkscreen are shown only here |

## Power connectors

J1 (pin 1 supply minus `VIN_N`, pin 2 supply plus VIN) and J2 (motor A/B/C) are Phoenix Contact MKDS 3 screw terminals, 5.08 mm pitch,
24 A nominal per pole: J1 = MKDS 3/2-5,08 (1711725), J2 = MKDS 3/3-5,08 (1711738).
Check the order numbers and ratings against Phoenix Contact's current datasheet before ordering.

## Last full DRC 

Run in parts, because the creepage check is very slow on the whole board:

- Whole board, all rules except creepage, with schematic parity: 0 errors, 0 parity issues, 0 unconnected items, and 3
  `silk_edge_clearance` warnings (library silkscreen of J1 and J2 at the board edge, clipped by the fab).
- Creepage, board area x ≥ 90 mm (all isolated copper is at x ≥ 103.5 mm): 0 violations of the 8 mm and 4 mm barriers.
