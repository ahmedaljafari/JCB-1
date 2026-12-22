# JCB-1: joint controller board for a surgical-style robot arm

Academic prototype. One board controls one motorized joint. It is inspired by publicly available information about surgical robots.

> **Not a medical device.** Not certified, not affiliated with any manufacturer, and must not be used on or connected to patients.

![Board, 3D view](JCB-1/renders/JCB-1_iso.png)

## Status

The design is complete and passes the automated checks. **The board has not been built or tested on hardware**, and it still needs an engineering review before ordering.

## Main features

- STM32G474 microcontroller, motor control at 20 kHz
- DRV8353 three-phase drive for 24-48 V brushless motors, 15 A RMS continuous design target (cooling plate needed)
- AS5047P motor encoder and BiSS-C joint encoder
- 6-axis force/torque bridge input, 24-bit (ADS131M08)
- Dual-channel Safe Torque Off input (not certified), hardware watchdog, brake output
- Isolated CAN-FD
- 6-layer PCB, 120 x 90 mm

## Contents

| Path | Content |
|---|---|
| [DESIGN.md](DESIGN.md) | Specification, design decisions, checks, bring-up steps |
| [JCB-1/](JCB-1) | KiCad 10 project, schematic PDF, 3D model, renders |
| [JCB-1/fab/](JCB-1/fab) | Gerbers, drill, BOM and placement files |
| [firmware/](firmware) | Firmware source, PC tests, CAN protocol |
| [mechanical/](mechanical) | Cooling plate drawing and DXF files |
| [sim/](sim) | Power-stage calculations |
| [tools/](tools) | Scripts used to generate and check the design |
| [BOM.csv](BOM.csv) | Bill of materials with notes |

## Known limits

- Reverse-polarity protection works only when the bus capacitors are discharged.
- 48 V is the maximum supply, with no margin above it.
- An external brake chopper is needed for large loads.
- Motor, gearbox and encoder values in the firmware are examples.
