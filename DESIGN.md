# JCB-1: 1-Axis Robotic Joint Control Board
### For academic use, inspired by the da Vinci 5 architecture. Rev C design specification

**Target module (chosen):** a 1-axis joint controller. It contains a BLDC/PMSM inverter, a dual absolute encoder (motor and joint output), an isolated CAN-FD link and an on-board 8-channel strain-gauge acquisition channel for a 6-axis force/torque (F/T) sensor. This covers both of the options in the request: the "Force Feedback Sensor Acquisition Board" is the F/T block (Section 1.6), and it can also be fitted on its own.

**Every block carries one of two tags:**
- **[public]**: the general architectural pattern is publicly described for the da Vinci 5 and similar surgical robots. Examples: one servo controller per joint, a deterministic real-time bus to a central controller, isolated power, hardware safety interlocks, and instrument-level force sensing ("Force Feedback" instruments).
- **[design choice]**: our own engineering decision. Intuitive Surgical has **not** published the schematics, part numbers, bus protocol, voltages or firmware of the da Vinci 5. Nothing in this document reproduces them.

> **Regulatory note:** this board is a lab prototype. It is **not** designed to IEC 60601-1 (MOPP/MOOP) or IEC 62304, and it must not be connected to a patient. The ratings of the safety-related blocks (STO, watchdog) are functional only; they are not SIL/PL-certified.

---

## 0. Top-level specification [design choice]

| Parameter | Value |
|---|---|
| Motor bus (VBUS) | 24–48 V. 48 V is the maximum steady supply, not a nominal value with tolerance on top: the TVS stands off exactly 48 V. SELV |
| Phase current | 15 A RMS continuous, 30 A peak for 2 s. **30 A is the amplitude of the sine wave**, not RMS: the current-sense range is about ±35 A |
| PWM | 20–40 kHz centre-aligned, 6-PWM, dead time in DRV8353 |
| Current loop | 20 kHz FOC on STM32G474 (Cortex-M4F @ 170 MHz, CORDIC/FMAC) |
| Motor encoder | AS5047P on-axis magnetic, 14-bit, SPI (commutation) |
| Joint encoder | External absolute BiSS-C / SSI over RS-485 (e.g., an RLS AksIM-2 or a Renishaw unit) |
| F/T sensing | 6 full bridges (+2 spare) → ADS131M08, 24-bit, simultaneous, up to 32 kSPS |
| Fieldbus | CAN-FD 1/5 Mbps, galvanically isolated (ISOW1044, integrated DC-DC) |
| Safety | 2-channel isolated STO input, external watchdog, OC/OV/UV/OT, holding-brake driver |
| PCB | 6 layers, 120 × 90 mm, 2 oz outer / 1 oz inner |

---

## 1. Block diagram

```mermaid
flowchart LR
  subgraph PWR["Power entry — PGND domain [public: isolated, monitored power]"]
    J1[J1 VBUS 24-48V<br/>MKDS 3 terminal 2p<br/>+ Q11, Q12 reverse protection] --> TVS[D1 5.0SMDJ48A TVS]
    TVS --> HS[U2 LM5069-2 hot-swap<br/>+ Q7, Q9 pass FETs + RSNS]
    HS --> BULK[C bulk 8x47uF/80V hybrid<br/>+ 6x2.2uF/100V MLCC]
  end

  subgraph INV["Inverter — PGND [public: per-joint servo amplifier]"]
    BULK --> BR[Q1..Q6 CSD19532Q5B<br/>3 half-bridges]
    DRV[U3 DRV8353RS<br/>gate drv + 3x CSA + buck] --> BR
    BR --> SH[R1..R3 2 mΩ low-side shunts]
    SH --> DRV
    BR --> J2[J2 motor U V W]
  end

  subgraph LOGIC["Logic — DGND/AGND [design choice]"]
    DRV -- buck 5V --> LDO1[U4 TPS7A2033 3V3D]
    DRV -- buck 5V --> LDO2[U5 TPS7A2033 3V3A]
    MCU[U1 STM32G474RET6<br/>FOC + safety logic]
    DRV <-- SPI1 + 6xPWM + ENABLE/nFAULT --> MCU
    DRV -- SOA/SOB/SOC --> MCU
    ENC1[U6 AS5047P motor enc] -- SPI1 --> MCU
    RS1[U7/U8 THVD1450 x2<br/>BiSS-C MA/SLO] -- SPI2 --> MCU
    RS1 --- J4[J4 joint encoder]
    WD[U10 TPS3431 watchdog] --> AND[U11 74LVC1G11 3-in AND]
    STO[U12/U13 ISO1211 x2 STO_A/B] --> AND
    AND -- DRV_EN --> DRV
    BRK[Q8 DMN6140L + D3 brake driver] --- J6[J6 holding brake]
    MCU --> BRK
  end

  subgraph FT["F/T acquisition — AGND [public: instrument force sensing]"]
    J5[J5/J9 6x bridge + excitation] --> AAF[RC anti-alias x8]
    AAF --> ADC[U9 ADS131M08<br/>24-bit simultaneous]
    REF[U14 REF5025 + U16 OPA197 buffer<br/>2.5V excitation] --> J5
    ADC -- SPI3 + DRDY + CLKIN --> MCU
  end

  subgraph ISO["Isolated comms — GND_ISO [public: deterministic real-time bus]"]
    MCU -- FDCAN1 --> CAN[U15 ISOW1044<br/>5 kVrms reinforced]
    CAN --> J3[J3/J10 CAN-FD daisy chain<br/>+ split termination]
  end
```

### 1.1 Isolated power: domains [public pattern / design choice values]
| Domain | Net | Source | Referenced to |
|---|---|---|---|
| Motor bus | `VBUS` (after hot-swap), `VIN` (before) | J1 | `PGND` |
| Gate/logic pre-reg | `+5V` | DRV8353R internal buck (LM5008A-class, ≤ 350 mA) | `PGND`→star |
| Digital 3.3 V | `+3V3D` | U4 TPS7A2033 | `DGND` |
| Analog 3.3 V | `+3V3A` | U5 TPS7A2033 (separate, ferrite-isolated input) | `AGND` |
| Bridge excitation | `VEXC` 2.5 V | U14 REF5025 + buffer | `AGND` |
| CAN bus side | `VISO` (internal) | ISOW1044 integrated DC-DC | `GND_ISO` |

**Galvanic isolation sits at the network boundary (CAN) and at the STO inputs.** The motor power stage and the MCU share one reference, the star point. This is the usual layout for compact joint drives, and the da Vinci-class architecture describes isolation at the system/arm level. Patient isolation in a real system lives in the medical-grade mains PSU (2×MOPP), not on the joint board.

### 1.2 MCU [design choice]
STM32G474RET6 (LQFP-64). It has three FDCAN controllers, 5 × 12-bit ADCs with hardware oversampling, 7 internal comparators with DACs (cycle-by-cycle OC into TIM1 BKIN2), CORDIC (fast Park/Clarke sin/cos) and an HRTIM. 24 MHz crystal → 170 MHz PLL.

### 1.3 Real-time communication [public: deterministic bus; design choice: CAN-FD]
- **Variant A (default, on this board):** isolated CAN-FD at 1 Mbps arbitration / 5 Mbps data, with the cycle synchronised by a SYNC frame from the master at 1–4 kHz. This is enough for a 7–8 joint arm at a 1 kHz outer loop.
- **Variant B (EtherCAT, daughter card):** LAN9252 ESC + 2 × magnetics + 2 × RJ45 on a mezzanine over SPI, distributed clocks for sub-µs sync. For EtherCAT, move the MCU to an STM32H723 (more SPI/Quad-SPI and RAM). Variant B is not included in this BOM.

### 1.4 Motor driver / amplifier [public: per-joint servo; design choice: parts]
DRV8353RS: 100 V smart gate driver with SPI-programmable IDRIVE/slew, VDS-sensing OCP, 3 current-sense amplifiers (gain 5/10/20/40 V/V) and an integrated buck. It drives 6 × CSD19532Q5B (100 V, 4.9 mΩ max). The low-side shunts are 2 mΩ: 30 A × 2 mΩ = 60 mV, and gain 20 → ±1.2 V around the CSA mid-rail of VREF/2 (1.65 V).

### 1.5 Protection circuits [public: hardware interlocks; design choice: implementation]
| Fault | Detection | Action (hardware-first) |
|---|---|---|
| Overvoltage transient | D1 5.0SMDJ48A | Clamps at 77.4 V (65 A, 10/1000 µs), under the DRV8353 **VM abs max of 80 V**. Keep the supply ≤ 48 V |
| Inrush / short at input | LM5069-2: gate ramp (C80), sense resistor, power limit | 0.2–0.35 A inrush; 27.5 A current limit; 120 W power limit for 0.5 ms, then auto-retry |
| Reverse polarity | Q11, Q12 in the supply return, gates from VIN through R60, 15 V clamp D7 | Blocks a reversed 48 V supply **only while VBUS is discharged** (§5.2). J1 pin 1 is `VIN_N`, **not** board PGND: connect measuring grounds to PGND, never bridge the two |
| Phase overcurrent | DRV8353 VDS monitor and shunt monitor (hardware, latched); firmware trip at 33 A in the same PWM cycle | Bridge off |
| Bus OV (regen) | ADC on VBUS_SNS | Firmware fades braking torque from 52 to 54 V, PWM off at 57 V. **No brake chopper on the board:** the bus absorbs only about 0.2 J. Loads with more energy need an external one on the supply |
| UV | LM5069 UVLO + DRV UVLO | Disable |
| Over-temp | NTC (power stage) → ADC; DRV OTW/OTSD | Derate / trip |
| Firmware hang | TPS3431 watchdog, 200 ms (10 k CWD pull-up) | WDO pulls NRST low → MCU reset and DRV_EN low |
| Safe Torque Off | 2 × ISO1211 (24 V field inputs STO_A, STO_B) | Both must be high → DRV_EN |
| Loss of torque → arm drop | Holding brake is spring-applied, power-to-release | Brake engages on any disable |

`DRV_EN = STO_A_OK · STO_B_OK · NRST` (U11 74LVC1G11). The watchdog output WDO is tied to NRST, so a timeout both resets the MCU and drops DRV_EN, and so does a debugger reset. The MCU can additionally hold PWMs low, but it **cannot override** a hardware disable.

### 1.6 F/T sensor acquisition [public: instrument force feedback; design choice: front-end]
- 6 strain-gauge full bridges (350 Ω typ.) for Fx, Fy, Fz, Tx, Ty, Tz, plus 2 spare channels (temperature compensation or a gripper force channel).
- **Ratiometric:** the bridges are excited from VEXC = 2.5 V (REF5025, buffered). The ADC uses its internal 1.2 V reference (REFIN is left open). VEXC is measured on AIN7 through a 20 k / 10 k divider (0.83 V), and firmware divides each bridge reading by it, which makes the result ratiometric. With the PGA at gain 32–128 the full scale is ±37.5…±9.4 mV, which suits a 2 mV/V bridge at 2.5 V → ±5 mV.
- Anti-alias RC per channel: 1 kΩ + 10 nF differential + 2 × 1 nF to AGND (datasheet guidance for CLKIN 2–8.2 MHz).
- CLKIN 8.095 MHz from TIM8 (170 MHz / 21; high-resolution mode, inside the datasheet's 0.3–8.192 MHz range). OSR 1024 → 3.95 kSPS per channel, all 8 channels sampled simultaneously.
- If a commercial F/T sensor with its own electronics is used (for example ATI or Bota): fit only J5 pins 1–4 as RS-485/CAN and leave U9 unpopulated.

---

## 2. Bill of materials
See `BOM.csv`. The **Verified** column shows what was checked on 2026-12-19, either against the manufacturer or distributor listing (MPN, package) or against the installed KiCad 10.0 library (footprint). Lead times change: DRV8353RSRGZR showed backorder at DigiKey with an ~18-week lead time, so order it first.

Key active parts:

| Ref | MPN | Function | KiCad footprint |
|---|---|---|---|
| U1 | STM32G474RET6 | MCU | Package_QFP:LQFP-64_10x10mm_P0.5mm |
| U2 | LM5069MM-2/NOPB | Hot-swap, 9–80 V | Package_SO:MSOP-10_3x3mm_P0.5mm |
| U3 | DRV8353RSRGZR | Gate driver + CSA + buck | Package_DFN_QFN:Texas_RGZ0048A_VQFN-48-1EP_7x7mm_P0.5mm_EP5.15x5.15mm_ThermalVias |
| Q1–Q6 | CSD19532Q5B | 100 V N-FET | Package_SON:VSONP-8-1EP_5x6_P1.27mm |
| U6 | AS5047P-ATSM | Motor encoder | Package_SO:TSSOP-14_4.4x5mm_P0.65mm |
| U7, U8 | THVD1450DR | RS-485 BiSS-C | Package_SO:SOIC-8_3.9x4.9mm_P1.27mm |
| U9 | ADS131M08IPBSR | 8-ch 24-bit ADC | Package_QFP:TQFP-32_5x5mm_P0.5mm |
| U10 | TPS3431SDRBR | Watchdog | Package_DFN_QFN:Texas_DRB0008A |
| U12, U13 | ISO1211DR | STO isolated inputs | Package_SO:SOIC-8_3.9x4.9mm_P1.27mm |
| U15 | ISOW1044DFMR | Isolated CAN-FD + DC-DC | Package_SO:SOIC-20W_7.5x12.8mm_P1.27mm |

KiCad 10 ships symbols for STM32G474RETx, ADS131M08, ISOW1044, THVD1450, ISO1211, LM5069 and TPS7A20. It ships **no** symbols for DRV8353RS, AS5047P or TPS3431. Draw those three from the datasheets, or import them from SnapEDA/Ultra Librarian, and always check pin numbers against the TI/ams datasheet.

---

## 3. Critical connections (netlist / pinout)

Pin **names** are given. Take the physical pin numbers from the KiCad symbol or CubeMX for U1, and from the datasheet for the others. Generate a CubeMX `.ioc` with this pin map to validate the alternate functions (AF).

### 3.1 STM32G474RET6 (U1) pin map
| MCU pin | AF / mode | Net | Goes to |
|---|---|---|---|
| PA8 | TIM1_CH1 | `PWM_AH` | U3 INHA |
| PA9 | TIM1_CH2 | `PWM_BH` | U3 INHB |
| PA10 | TIM1_CH3 | `PWM_CH` | U3 INHC |
| PA7 | TIM1_CH1N | `PWM_AL` | U3 INLA |
| PB0 | TIM1_CH2N | `PWM_BL` | U3 INLB |
| PB1 | TIM1_CH3N | `PWM_CL` | U3 INLC |
| PA0 | ADC12_IN1 | `ISNS_A` | U3 SOA (via 100 Ω / 1 nF) |
| PA1 | ADC12_IN2 | `ISNS_B` | U3 SOB |
| PA2 | ADC1_IN3 | `ISNS_C` | U3 SOC |
| PC0 | ADC12_IN6 | `VBUS_SNS` | VBUS ÷ 20 (95.3 k / 4.99 k, 0.1 %) |
| PC1 | ADC12_IN7 | `NTC_SNS` | 10 k NTC divider near the FETs |
| PB3 / PB4 / PB5 | SPI1 SCK/MISO/MOSI | `SPI1_*` | U3 SCLK/SDO/SDI, U6 CLK/MISO/MOSI |
| PA4 | GPIO out | `CS_DRV` | U3 nSCS |
| PC4 | GPIO out | `CS_ENC` | U6 CSn |
| PB13 / PB14 | SPI2 SCK / MISO | `BISS_MA` / `BISS_SLO` | U7 D (driver, DE=1) / U8 R (receiver, RE=0) |
| PC10 / PC11 / PC12 | SPI3 SCK/MISO/MOSI | `SPI3_*` | U9 SCLK/DOUT/DIN |
| PA15 | GPIO out | `CS_ADC` | U9 nCS |
| PC6 | EXTI | `ADC_DRDY` | U9 nDRDY |
| PC7 | TIM8_CH2 (8.095 MHz)\* | `ADC_CLKIN` | U9 CLKIN |
| PA11 / PA12 | FDCAN1_RX / FDCAN1_TX | `CAN_RXD` / `CAN_TXD` | U15 RXD / TXD |
| PB10 | GPIO out | `MCU_EN` | U3 ENABLE via U11 (see 3.4) |
| PB11 | EXTI, pull-up | `nFAULT` | U3 nFAULT (open-drain) |
| PB12 | TIM1_BKIN | `nFAULT` / `DRV_EN` mon | Hardware break |
| PB6 | GPIO out | `BRAKE_EN` | Q8 gate (100 Ω, 100 k pulldown) |
| PB7 | GPIO out | `WDI` | U10 WDI |
| PC13 / PC14 | GPIO in | `STO_A_OK` / `STO_B_OK` | U12/U13 OUT (diagnostics) |
| PA13 / PA14 | SWDIO / SWCLK | `SWD*` | J7 Tag-Connect |
| PG10-NRST | NRST | `NRST` | J7, 100 nF |
| PB8-BOOT0 | BOOT0 | — | 10 k to DGND |
| PF0 / PF1 | OSC_IN / OSC_OUT | `HSE_*` | Y1 24 MHz, 2 × 10 pF |
| PA2/PA3 alt | USART2 | debug | Test points (PA2 is shared: choose one) |

\* 170 MHz / 21 = 8.095 MHz is the nearest integer divide; it is in range, but the 32/OSR rate shifts accordingly. For exactly 8.192 MHz, fit Y2 (oscillator, DNP option).

### 3.2 DRV8353RS (U3)
| U3 pin | Net | Notes |
|---|---|---|
| VM, VDRAIN | `VBUS` | VDRAIN Kelvin to the high-side drains; 0.1 µF + 10 µF/100 V local |
| GHA/GHB/GHC | `GH_A..C` | 0 Ω/5 Ω gate resistor footprints to Q1/Q3/Q5 gates |
| SHA/SHB/SHC | `PH_A..C` | Kelvin to the switch nodes |
| GLA/GLB/GLC | `GL_A..C` | To Q2/Q4/Q6 gates |
| SPA/SNA (…B, C) | `SP_x` / `SN_x` | **Kelvin** traces to the shunt pads, routed as a differential pair |
| SOA/SOB/SOC | `ISNS_A..C` | To the ADC (3.1) |
| VREF | `+3V3A` | Sets the CSA mid-scale |
| CPH/CPL, VCP | — | 47 nF flying cap, 1 µF VCP to VM |
| VGLS | — | 1 µF to PGND |
| Buck: SW, FB, VIN, BST | `+5V` | Inductor 47 µH (SRR1260 class), set 5 V |
| ENABLE | `DRV_EN` | From U11 |
| nFAULT | `nFAULT` | 10 k pull-up to +3V3D |
| nSCS/SCLK/SDI/SDO | SPI1 | |
| GND, PGND, exposed pad | `PGND` | Thermal vias to L2/L5 |

### 3.3 Power stage
`VBUS` → Q1/Q3/Q5 drain. Q1 source = Q2 drain = `PH_A` → J2.1 (J2 is A/B/C on pins 1/2/3, west to east, the same order as the three phase pours, so they reach the connector without crossing). Q2 source → R1 (2 mΩ) → `PGND`, and likewise for B/C. Snubber footprint per phase: 2.2 Ω + 1 nF/100 V (DNP by default). Bulk capacitors go as close to the high-side drains as possible. Minimise the loop between the hot-loop MLCCs (Q1 drain to the R1 low end).

### 3.4 Safety chain
```
STO_A_24V ─ U12 ISO1211 (RSENSE 562Ω) ─ STO_A_OK ┐
STO_B_24V ─ U13 ISO1211                ─ STO_B_OK ┼─ U11 74LVC1G11 ─ DRV_EN ─ U3.ENABLE
          U10 TPS3431 WDO ─ NRST (MCU) ── ┘                └─ R 100k to DGND (fail-safe low)
MCU_EN (PB10) ─ U10 EN (the MCU can arm the watchdog but cannot bypass it)
```
The field side of U12/U13 uses its own `GND_FIELD` (from J8, the 24 V safety connector). It is a separate island on the isolated side of the barrier.

### 3.5 CAN-FD (U15 ISOW1044)
VCC/VIO ← `+5V`/`+3V3D`. TXD/RXD ↔ FDCAN1. STB → DGND (normal mode). Bus side: CANH/CANL → J3 and J10, which pass the bus straight through for the daisy chain. Termination: 2 × 60.4 Ω with 4.7 nF to `GND_ISO`, enabled by jumper JP1 at the end node only. Add a PESD2CAN-class TVS (option) and a common-mode choke footprint (DNP). Two ferrite beads go on the VISO/GND_ISO outputs, as the datasheet recommends for EMI.

### 3.6 Encoders
- **U6 AS5047P:** VDD = VDD3V = +3V3D (3.3 V mode), 100 nF + 10 µF. SPI mode 1. Mount it on the bottom side, centred on the motor shaft magnet, if the board is shaft-mounted. Otherwise put it on a remote mini-PCB.
- **BiSS-C:** U7 THVD1450 is a driver only (DE high, RE high) for MA±. U8 is a receiver only (DE low, RE low) for SLO±. Fit 120 Ω termination at the board for SLO. J4: 1 `+5V_ENC` (polyfuse 200 mA), 2 GND, 3 MA+, 4 MA−, 5 SLO+, 6 SLO−.

### 3.7 F/T connector J5 (JST GH 8-pin per bridge pair, or a Hirose DF13 alternative)
`VEXC+`, `VEXC−(AGND)`, `AIN0P/AIN0N` … `AIN5P/AIN5N`. In practice use 2 × 8-pin, or a single 16-pin Molex Pico-Lock. Each signal pair gets its own twisted pair with an overall shield; the shield goes to chassis through 1 nF‖1 MΩ at the connector.

---

## 4. PCB design rules

### 4.1 Stackup: 6 layers, 1.6 mm, FR-4 Tg ≥ 170 [design choice]
| L | Use | Cu | Dielectric to next |
|---|---|---|---|
| L1 | Components, power stage, hot loop, short signals | 2 oz (70 µm) | 0.11 mm prepreg |
| L2 | **Solid GND** (PGND under the power area, AGND/DGND regions, joined at the star) | 1 oz | 0.40 mm core |
| L3 | Signals (SPI, PWM), routed orthogonally to L4 | 1 oz | 0.36 mm prepreg |
| L4 | `VBUS` pour (power zone) + `+5V`/`+3V3` pours | 1 oz | 0.40 mm core |
| L5 | **Solid GND** | 1 oz | 0.11 mm prepreg |
| L6 | Power-current copper (phases, VBUS duplicate), bottom encoder | 2 oz | — |

L1/L2 and L5/L6 use thin prepreg so the hot loop has minimum inductance; this gives about 50 Ω for a 0.2 mm trace on L1. Use your fab's impedance calculator.

### 4.2 Trace widths (IPC-2152 / IPC-2221 external, ΔT = 20 °C)
| Net class | Current | Width (2 oz outer) | Notes |
|---|---|---|---|
| `PHASE` (PH_A..C), `VBUS`, `PGND` power | 15 A RMS / 30 A pk | **≥ 6 mm, or pours on L1 + L6** stitched with ≥ 12 × 0.4 mm vias per transition | 15 A @ 2 oz external ≈ 4 mm minimum; doubled on L1+L6 for margin and thermals |
| Shunt Kelvin `SP_x/SN_x` | µA | 0.2 mm, differential pair, 0.2 mm gap | Taken from the shunt pad inner edges |
| Gate `GH_x/GL_x` + return `PH_x`/`PGND` | 1 A pk | 0.4 mm, paired with its return | < 20 mm, no vias if possible |
| `+5V`, `+3V3D`, `+3V3A` | < 0.5 A | 0.4–0.6 mm or pour | |
| Brake | 1 A | 0.6 mm | |
| Default signal | — | 0.15 mm / 0.15 mm space | |
| CAN H/L | — | 0.2 mm diff pair, 120 Ω diff | Short; length match is not critical |
| ADC inputs `AIN*` | — | 0.15 mm diff pair, AGND guard pour | Keep away from SW/PH nodes |

Vias: 0.3 mm drill / 0.6 mm pad for signal; 0.4/0.8 mm for power (≈ 1.5 A each). Plated thermal vias in the DRV8353 EP and under the FET drain tabs.

### 4.3 Ground strategy
- Use **one continuous ground reference** on L2/L5, partitioned by placement into PGND (power stage), DGND (MCU, encoders, digital) and AGND (ADS131M08, REF, CSA outputs). Do not cut slots in the planes under any signal that crosses regions.
- They are distinct **nets** in the schematic, joined by `NT1` (net-tie, 2 mm) at **a single star point** located at the DRV8353 PGND/AGND pin. DGND→AGND joins through NT2 at the ADS131M08 AGND/DGND pins. This keeps phase return currents out of AGND, and the DRC can enforce it (see `JCB-1.kicad_dru`).
- `GND_ISO` (CAN bus side) and `GND_FIELD` (STO side) are **true islands**: no copper crosses the barrier on any layer. Stitching capacitance across the barrier comes only from the ISOW1044's own design. Add an optional 2.2 nF Y2 capacitor footprint for EMI (DNP).

### 4.4 Clearance & creepage
| Between | Working V | Required (source) | Rule used |
|---|---|---|---|
| `VBUS`/`PH_x` ↔ anything, outer layers, uncoated | ≤ 60 V | 0.6 mm (IPC-2221B Table 6-1, B2, 51–100 V) | **0.6 mm** |
| Same, outer layers, conformal coated | ≤ 60 V | 0.13 mm (B4) | 0.6 mm kept (rework margin) |
| Same, inner layers | ≤ 60 V | 0.1 mm (B1) | **0.2 mm** |
| Logic ↔ logic | 3.3–5 V | 0.1 mm | 0.15 mm |
| DGND side ↔ `GND_ISO` (U15 barrier) | functional; device rated 5 kVrms reinforced | Keep the board ≥ the package's own creepage, ~8 mm for SOIC-20W | **8.0 mm** on all layers, with a routed slot under U15 optional |
| DGND ↔ `GND_FIELD` (U12/U13, SOIC-8) | 24 V field | Package creepage ~4 mm | **4.0 mm** |
| Medical patient isolation | — | IEC 60601-1: 2×MOPP at 250 Vrms ≈ 8 mm creepage / 5 mm air, 4 kVrms test | **Not addressed on this board.** Handle it in the PSU and the system design |

---

## 5. KiCad project (`JCB-1/`) and generators

| File | What it is |
|---|---|
| `JCB-1/JCB-1.kicad_pro` | Project: net classes (POWER, GATE, KELVIN, ANALOG, ISO, FIELD) assigned by net-name pattern, fab minimums |
| `JCB-1/JCB-1.kicad_sch` | Full schematic, one sheet, 201 parts in 9 framed blocks. Every signal is a drawn wire, inside a block and from block to block (junction dots at every T); net labels only name the wires. Supply/ground rails use power symbols (VBUS, +3V3D, PGND, AGND, ...), with neighbouring parts on one rail joined by a drawn wire |
| `JCB-1/JCB.kicad_sym` + `sym-lib-table` | Custom symbols DRV8353RS, AS5047P, TPS3431 (pin numbers from the TI/ams datasheet pin tables) |
| `JCB-1/JCB-1.kicad_pcb` | 120 × 90 mm, 6-layer board: all footprints placed by block, every pad on its net, GND/AGND/PGND/GND_FIELD/GND_ISO planes on In1/In4, VBUS/+3V3 planes on In3 |
| `JCB-1/JCB-1.kicad_dru` | Custom DRC rules (same as the top-level copy) |
| `JCB-1/JCB-1.step` | 3D model of the assembly for MCAD |
| `JCB-1/renders/*.png` | 3D renders: top, bottom, isometric |
| `JCB-1/JCB-1_schematic.pdf` | Schematic plot |
| `JCB-1/JCB-1_BOM_grouped.csv` | BOM exported from the schematic (refs, value, footprint, MPN, qty) |
| `tools/netlist.py` | Single source of truth: parts, footprints, pin → net |
| `tools/gen_sch.py` | netlist.py → wired schematic (grid maze router: orthogonal wires, bend-minimised, crossings only at right angles without a junction). Needs gcc in PATH, or its bin folder in `HOSTGCC`, for `tools/sch_route.c`, the search kernel for the wires between blocks |
| `tools/sch_common.py` | Custom symbol definitions and pin mapping shared by the generator and the checker |
| `tools/check_netlist.py` | Compares KiCad's netlist of the drawn schematic with netlist.py pin by pin (catches any open or short in the wiring) |
| `tools/gen_pcb.py` | KiCad-exported netlist → placed PCB with planes (run with KiCad's Python). The half-bridges are fixed vertical stacks (caps → HS FET → LS FET → shunt) in columns A/B/C at x = 41.5/53.5/65.5 mm, ordered like U3's driver pins |
| `tools/route_supply.py` | Routes the supplies (run after `route_input.py`): the DRV8353 buck (pin 42 → D4/L1 → +5V pour, with its VCC/BST/RT/RCL/FB parts escaping pins 43–48 in pin order), the charge pump, VGLS, DVDD and AVDD caps, the PGND–GND and AGND–GND net ties, +5V to the LDOs and 5 V loads, the isolated/encoder 5 V rails, and every plane-net pad into its own plane. Vias go only where the inner plane at that spot is the pad's own net; pads over another region get a trace to their own |
| `tools/route_signals.py` | Routes the signal nets (run after `route_supply.py`). It joins every net that is still split into copper islands, nearest pair first, using 0.2 mm tracks on F.Cu, In2.Cu and B.Cu (0.15 mm next to the 0.5 mm-pitch ICs). It uses weighted A* and, when a net can't finish, rip-up and reroute of the nets crowding its ends. It knows the netclass clearances, the 1.5 mm analog-to-gate rule, the 4 mm STO field and 8 mm CAN barriers (no entry stub from the centre of isolator pads), and keepout areas, including the ones inside footprints. Set `ROUTE_NETS=a,b` to route only those nets |
| `tools/merge_ses.py` | Adds a Freerouting session to the board without touching finished nets. It imports the `.ses` into a scratch copy, then copies back only the new tracks and vias on nets that are still open, so other nets keep their copper exactly as it was |
| `tools/place_silk.py` | Places reference designators on the silkscreen clear of pads, silk lines and other labels; a label with no free spot goes to the Fab layer |
| `tools/prune_dangling.py` | Removes dead track stubs and vias left by rip-ups, using KiCad's own dangling-end test |
| `tools/swap_connectors.py` | Replaces J1/J2 in place on the routed board with Phoenix MKDS 3 terminal blocks (24 A) and widens the VIN/PGND and phase pours to the new pads |
| `tools/export_fab.sh` | Gerbers, drill files, pick-and-place, BOM, assembly PDFs and a Gerber zip into `JCB-1/fab/` |
| `tools/route_input.py` | Routes the input path (run after `route_power.py`): J1 → 5.0SMDJ48A TVS → 2 mΩ sense resistor → hot-swap FET Q7 → VBUS, as F.Cu + B.Cu pours with via arrays; Kelvin lines from RSNS1 to the LM5069; its divider/timer/power-limit/PGOOD/gate parts by the same maze router |
| `tools/route_power.py` | Routes the power stage (run after `gen_pcb.py`): hot-loop pours with solid pad connection and via arrays, phase pours to J2 on F.Cu + B.Cu, DRV8353 dog-bone fan-out, gate drive and Kelvin sense (SHx, SPx/SNx from the inner edges of each shunt's pads) by a small 3-layer maze router |

To regenerate everything after editing `tools/netlist.py`:
```
python tools/gen_sch.py JCB-1
kicad-cli sch export netlist -o JCB-1/JCB-1.net JCB-1/JCB-1.kicad_sch
python tools/check_netlist.py JCB-1/JCB-1.net      # must print 0 errors
"C:\Program Files\KiCad\10.0\bin\python.exe" tools/gen_pcb.py JCB-1
"C:\Program Files\KiCad\10.0\bin\python.exe" tools/route_power.py JCB-1
"C:\Program Files\KiCad\10.0\bin\python.exe" tools/route_input.py JCB-1
"C:\Program Files\KiCad\10.0\bin\python.exe" tools/route_supply.py JCB-1
"C:\Program Files\KiCad\10.0\bin\python.exe" tools/route_signals.py JCB-1
kicad-cli pcb drc --refill-zones --save-board --schematic-parity JCB-1/JCB-1.kicad_pcb
```
**These steps give a rev A style board, not this one.** Rev B also has the steps in §5.1 and a few corrections made directly on the board, so `JCB-1.kicad_pcb` is now the master.

Regenerating overwrites the PCB, so once you start routing by hand, make changes in the schematic and use **Update PCB from Schematic** instead.

### 5.1 Verification status (KiCad 10.0.7, 2026-12-19)
- **ERC: 0 errors, 0 warnings.**
- **Wiring check:** all 691 symbol pins of the wired schematic sit on the intended net from netlist.py: 0 opens, 0 shorts. No signal is joined only by a label: all 48 links between blocks are drawn wires.
- **DRC schematic parity: 0 issues.** Every footprint is linked to its symbol, and the nets match.
- **DRC (custom rules, schematic parity): 0 errors, 0 parity issues, 0 unconnected items, 3 warnings.** The warnings are `silk_edge_clearance`: library silkscreen lines of J1 and J2 that cross the board edge, clipped by the fab.
- **Creepage: 0 violations**, checked separately for the 8 mm (CAN) and 4 mm (STO) barriers on the part of the board with x ≥ 90 mm. All isolated copper lies at x ≥ 103.5 mm, so nothing left of 90 mm can matter. The check first found the inner STO and CAN planes only 4 mm apart instead of 8 mm; they are now 8.4 mm apart, and a rule in `JCB-1.kicad_dru` covers that pair. On a full board the creepage check takes over an hour.
- **Gerbers against the netlist** (`tools/check_gerbers.py`): all 691 pins are in the copper Gerbers, each on the right net.
- **Power stage routed** (`tools/route_power.py`): every connection of Q1–Q6, R1–R3, R11–R16, C1–C8 and J2, and the DRV8353 gate-drive, Kelvin and supply pins, is complete. Each column is a vertical hot loop: 2 × 2.2 µF caps → HS drain tab (9 vias to the In3 VBUS plane) → switch-node pour (12 vias to the B.Cu phase pour) → LS source pour → 2 mΩ shunt → shunt-return pour (7 vias to the In1/In4 PGND planes); cap returns have 10 vias each. Gate drive is 0.4 mm (0.3 mm inside the U3 fan-out) and leaves through 4.7 Ω resistors beside each gate pin; SHx taps the switch node next to the HS source pins; SPx/SNx are taken between the inner edges of each shunt's two pads. Vias inside the FET drain tabs are via-in-pad: order them **filled and capped** (IPC-4761 type VII), or move them out of the pads. On the earlier board the phase outputs were in fact open; see the power stage fix below. *(Rev A text; rev B adds Q9 beside Q7 and replaces C1/C2 with eight capacitors, §5.2.)*
- **Input path routed** (`tools/route_input.py`): J1 → D1 (TVS) → RSNS1 → Q7 → VBUS runs as one straight chain of pours on F.Cu and B.Cu (VIN 9 + 4 vias, PGND 14 vias into the In1/In4 planes, Q7 drain 12 vias, Q7 source 12 vias into the In3 VBUS plane). The LM5069 senses RSNS1 with Kelvin lines from the inner edges of its pads. UVLO/OVLO dividers sit left of U2; timer cap, power-limit resistor and PGOOD pull-up sit right of it; the gate goes through R4 beside Q7's gate pin. The 9 vias in Q7's drain pad are via-in-pad (fill and cap, like the inverter FETs). *(Rev A text; rev B adds Q9 beside Q7 and replaces C1/C2 with eight capacitors, §5.2.)*
- **Power stage fix:** under each shunt, the ground-via row cut the B.Cu phase pour in two, so the switch node did not reach J2 on the earlier board. The shunt's PGND vias now sit left of the column centre and the B.Cu pour widens to the right past them, leaving a 3.6 mm channel. Completion is now checked per net, counting zone-to-zone items too, not per part.
- **Supplies routed** (`tools/route_supply.py`):
  - **Buck:** pin 42 runs straight into D4's cathode, and a SW pour carries it to L1. D4's anode, C14 and C18 return into a small PGND pour with 4 vias, which also holds NT1's PGND pad (the single PGND–GND star point).
  - **U3 pins 43–48** escape in pin order to C14, C18, C19, R17, R18 and R20, in a nested fan.
  - **West pins:** the charge pump and VGLS caps sit against pins 2–7. The gate fan-out's via row now starts at pin 8 and spreads downward, which frees room for them.
  - **DVDD and AVDD:** C17 and C16. The local GND, AGND and +3V3A islands at U3 run as traces to their own planes on the logic side, because the planes under U3 are PGND/VBUS.
  - **+5V and the other rails:** +5V runs from the buck to both LDOs, FB1, F1 and the CAN isolator. +5V_A, +5V_ENC, VISO, VISO_RAW and GND_ISO_RAW are done too.
  - **Plane pads:** every SMD pad of GND, AGND, +3V3D, +3V3A, GND_ISO, GND_FIELD, PGND and VBUS has its via, including both mounting pads of each connector.
  - **Router rules:** the router follows the DRU's isolation (4 mm field, 8 mm CAN) and analog-to-gate (1.5 mm) clearances.
- **Signals routed: all of them. No open connection is left on the board.** Rev A stopped at 140 of 148. The cause was the placement, not the router: the logic parts sat too far from their chips. How rev B was done:
  1. `tools/rev_b_power.py` puts the power changes (§5.2) on the board.
  2. `tools/place_logic.py` + `tools/place_logic.c` place the logic parts again by simulated annealing: decoupling capacitors at their pins, the crystal beside U1, U1 turned so its PWM pins face U3. In rev A, U9's capacitors were 27–35 mm away and the crystal's load capacitors about 20 mm: a real defect, not only a routing obstacle.
  3. `tools/fr_prep.py` removes the old logic wiring, protects the power stage and exports the DSN with keepouts for the isolation barriers. Freerouting 2.6.0 routes it (12 passes, optimizer off).
  4. `tools/fr_import.py` imports the session and clips tracks at the isolators' pads.
  5. `tools/route_signals.py` closes the last 9 short connections, at the isolators and at U1 pin 45.
- **Planes** (`tools/check_planes.py`): every plane is one piece per region and tied by its own vias; 0 floating pieces.
- **Silkscreen:** `tools/place_silk.py` puts each reference designator at the first free spot around its part, at 0.8 mm. A label with no free spot is on the Fab layer only, which goes into the assembly PDFs.
- **Differential pairs** (CAN, BiSS) are short and not length-tuned. The 120 Ω impedance depends on the fab's stackup: give the fab the width and spacing, and have them confirm it.
- **Fabrication outputs** (`tools/export_fab.sh` → `JCB-1/fab/`): Gerbers for the 6 copper layers, mask, paste, silk and outline; Excellon drill files (PTH/NPTH) with maps; a Gerber job file; a zip; the BOM (CSV, grouped by MPN); pick-and-place (CSV, mm); and assembly PDFs, top and bottom. Read `JCB-1/fab/README.md` before ordering.
- **J1/J2 current rating (fixed):** J1 (input) and J2 (motor) were Micro-Fit 3.0 (about 8.5 A per contact, below the 15 A RMS spec). They are now Phoenix Contact MKDS 3 screw terminal blocks, 5.08 mm pitch: J1 = MKDS 3/2-5,08 (1711725), J2 = MKDS 3/3-5,08 (1711738), 24 A nominal per pole per the Phoenix datasheet (confirm the order number and rating against the current datasheet before ordering). `tools/swap_connectors.py` replaced them in place on the routed board: J1 at the left edge (pin 1 PGND, pin 2 VIN, wire entry facing out, front 0.8 mm past the edge), J2 at the bottom edge (pins A/B/C), with the VIN/PGND and phase pours widened to the 5.08 mm pads. Wire gauge for 15 A: at least 1.5 mm² (AWG 16), better 2.5 mm².
- **3D:** J1/J2 now use the KiCad library STEP models of the MKDS 3 blocks, so they show in the renders and the STEP export.

### 5.2 Power stage, rev B (2026-12-22)

Desk calculations and behavioural simulation (`python sim/power_stage.py`), **not vendor models and not measurements**.

| Problem in rev A | Rev B | Result |
|---|---|---|
| Bus ripple, up to 9.7 A RMS, went into two electrolytics rated under 1 A each | C1, C2, C74–C79: 8 × Panasonic EEH-ZA1K470P hybrid, 47 µF 80 V, 1.7 A at 100 kHz each | 1.20 A per capacitor, 71 % of the rating. The ripple is at 40 kHz; Panasonic's derating factor for that frequency was not found, 0.8 is assumed. Check it |
| TVS clamped at 82 V, above the DRV8353's 80 V | D1: 5.0SMDJ48A, same footprint | 77.4 V at 65 A. No margin for a supply above 48 V. A 100 V surge through 1 µH + 50 mΩ gives about 92 V and 118 A at VIN (limit 100 V there) and 50 V on VBUS, which feeds the DRV8353 |
| Hot-swap FET left its safe operating area at start-up and into a short (2.2 A at 48 V for 4.7 ms) | Second FET Q9 in parallel; gate ramp C80 with D6, Q10, R59; R9 24 k (120 W); C9 10 nF (0.5 ms) | Start-up: 0.23 A for 141 ms (worst 0.34 A), allowed 0.46 A. Short circuit: 2.5 A for 0.47 ms, margin 1.5 at 75 °C case; 1.15 with the slowest timer. SOA read off figure 10 of the datasheet |
| Six bridge FETs, 7.6–9.5 W, no cooling | Holes H5, H6 for an aluminium plate under the board, drawing in `mechanical/` | **Plate required** for more than a few amps, see below |
| "30 A peak" undefined | Amplitude (§0) | DC input ≤ 23 A at the firmware's 0.94 duty limit; the LM5069 limits at 24 A or more |

**Reverse polarity (rev C):** Q11 and Q12 carry the supply current in the return line, about 0.5 W each at 15.9 A. `tools/rev_c_reverse.py` made the change.
**Limit:** with VBUS still charged, the body diodes of Q7/Q9 feed VIN and keep Q11/Q12 on, so a reversal at that moment is not blocked.
After unplugging, wait until VBUS is below 2 V before connecting J1 again.

**Cooling plate:** `mechanical/cooling_plate.pdf` and `.dxf`, plus `cooling_pad.dxf` for the insulating pad (made by `tools/cooling_plate.py`). The bottom
copper there is live, so the pad must cover the plate fully. The plate must be screwed to the chassis: alone it is too small to shed 10 W.
Rough estimate, FET to plate: 20 K/W for each FET. Measure the FET case temperature at bring-up.

**Other numbers:** phase copper is 4.2 mm wide at its narrowest (y ≈ 68 mm, B.Cu, 2 oz), about 20 °C rise at 15 A. FET conduction
0.94 W each. Switching 0.65 W per half-bridge at 20 kHz if the edges take 50 ns: check on a scope. Q7 and Q9 share about 2 W.

**Not checked:** EMI, real thermal resistance, loop stability on a real motor. These belong to the bring-up in §6.

### 5.3 Firmware

`firmware/` holds the firmware for U1: current (FOC), speed and position loops, trips, STO and watchdog handling, BiSS-C joint encoder,
force/torque calibration, settings in flash, CAN-FD. It compiles and passes its PC tests (5266 checks, with a simulated motor, gearbox
and loaded joint in the loop). **It has never run on a board**, and its motor, gear and gain values are examples. See `firmware/README.md`.
0. After any unplugging, wait until VBUS is below 2 V before connecting J1 again (§5.2, reverse polarity).

## 6. Bring-up order
1. Power with a current-limited supply (100 mA, 24 V), no motor: check +5 V, +3V3D, +3V3A, and confirm the DRV is held off by ENABLE low.
2. SWD flash. Read the DRV8353 SPI registers. Check AS5047P angle and ADS131M08 ID.
3. CAN-FD loopback, then 2 nodes.
4. Close the STO loop and the watchdog: verify that DRV_EN drops when either channel or the watchdog fails.
   **Fault injection: is the encoder readback still alive after STO?** Not measured yet. Expected from the design: yes, because STO only pulls DRV_EN low; the 5 V buck in U3 is a separate die (§3) that ENABLE does not control, so +3V3D and +5V_ENC stay up, and the firmware keeps reading both encoders in the FAULT state.
   With the drive enabled (repeat at standstill and while turning), open STO_A, then STO_B, then both. Turn the shaft by hand after the stop, then close STO again and record:

   | Record | Expected | Measured |
   |---|---|---|
   | +5V, +3V3D, +5V_ENC during and after the STO edge | no dip that resets U1 | |
   | Joint encoder: `0x281` flag bit 0, and position follows the shaft | stays 1, follows | |
   | Motor encoder: `0x281` flag bit 4, motor speed follows the shaft; `enc_err` over SWD (U6 shares SPI1 with the disabled U3) | stays 1, follows, no new errors | |
   | Joint position before STO, after the stop and after recovery | same reference, no jump | |
   | Longest gap in readback while U3 is set up again after STO closes | short, no `F_ENC` | |

   Repeat with a watchdog timeout. That case is different: WDO also resets U1, so readback stops until the firmware has restarted. Record how long, and whether the absolute position comes back correct.
   Then, with the power off, lift R57 (motor encoder data line), power up again with STO open: `0x281` bit 4 must read 0. Refit R57 afterwards.
5. Motor: open-loop V/f at 10 % duty → current loop → encoder alignment → speed loop → position loop.
6. F/T: zero offset, then a 6 × 6 calibration matrix with known loads.
