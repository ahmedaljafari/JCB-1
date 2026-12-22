#!/bin/bash
# Fabrication outputs for JCB-1 (run from the folder that holds JCB-1/): Gerbers, drill, pick-and-place, BOM, then a zip.
K="C:/Program Files/KiCad/10.0/bin/kicad-cli.exe"
cd "$(dirname "$0")/../JCB-1" || exit 1
mkdir -p fab && find fab -mindepth 1 -maxdepth 1 ! -name README.md -exec rm -rf {} + && mkdir -p fab/gerber   # keep the hand-written README
"$K" pcb export gerbers --subtract-soldermask --check-zones -o fab/gerber \
  -l F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts JCB-1.kicad_pcb
"$K" pcb export drill --format excellon --excellon-separate-th --generate-map --map-format gerberx2 -o fab/gerber/ JCB-1.kicad_pcb
"$K" pcb export pos --format csv --units mm --side both --exclude-dnp -o fab/JCB-1_pos.csv JCB-1.kicad_pcb
"$K" sch export bom --fields "Reference,Value,Footprint,MPN,\${QUANTITY}" --group-by Value,Footprint,MPN \
  -o fab/JCB-1_bom.csv JCB-1.kicad_sch
"$K" pcb export pdf --mode-single -l F.Fab,Edge.Cuts -o fab/JCB-1_assembly_top.pdf JCB-1.kicad_pcb
"$K" pcb export pdf --mode-single -l B.Fab,Edge.Cuts --mirror -o fab/JCB-1_assembly_bottom.pdf JCB-1.kicad_pcb
( cd fab && powershell -NoProfile -Command "Compress-Archive -Force -Path gerber/* -DestinationPath JCB-1_gerbers.zip" )
ls -1 fab fab/gerber
