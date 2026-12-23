# JCB-1 firmware (bench bring-up)

Bare-metal C for the STM32G474RET6, no HAL. **It compiles and its logic is tested on a PC. It has never run on a board.**

| File | Content |
|---|---|
| `src/pins.h` | The pin map. `python tools/check_pins.py` compares it with the schematic source |
| `src/foc.c` | Current loop maths: Clarke/Park, PI with anti-windup, SVPWM |
| `src/safety.c` | State machine (init, idle, align, run, fault), trips, I²t, derating, regeneration limit |
| `src/motion.c` | Position and speed loops, 1 kHz: motion profile, soft limits, following-error and overspeed trips |
| `src/sensors.c` | BiSS-C frame and CRC, force/torque calibration, settings block with CRC |
| `src/proto.h` | SPI words for DRV8353RS, AS5047P, ADS131M08; CAN frame decoding |
| `src/main.c` | Clocks, peripherals, 20 kHz control interrupt, 1 ms supervisor |
| `src/startup.c`, `stm32g474re.ld` | Vectors, reset, memory map |
| `test/test_host.c` | PC tests, including the current loop closed around a simulated motor |

Build and test: `HOSTGCC=<gcc bin> ARMGCC=<arm-none-eabi bin> bash firmware/build.sh`. Output: `build/jcb1.hex`.

## Before the first power-up
1. Set these for your hardware: `POLE_PAIRS`, `MOTOR_R`, `MOTOR_L`, `JENC_BITS`, `JENC_DIR` in `main.c`, and the gear ratio and gains
   (`motion_default` in `motion.c`, or over CAN). The values there are examples for a simulated motor.
2. Program with the motor disconnected and a current-limited 24 V supply (DESIGN.md §6).
3. Turn the motor shaft by hand and check that the encoder counts in the same direction as phases A → B → C. If not, swap two motor wires.
4. On a scope, check the PWM polarity, the 100 ns dead time and the ADC trigger point before connecting a motor.
5. Register addresses and bit fields were checked against ST's `stm32g474xx.h`. Still to compare with RM0440 by hand: the FDCAN
   message-RAM offsets, `ADC_CCR.CKMODE`, the TIM1 `CMS`/`MMS` fields, and the ADC injected trigger number for TIM1_TRGO.
6. Try torque mode first, then speed, then position, with the joint unloaded and low limits.

## CAN-FD (1 / 5 Mbit/s, node 1), little endian
The last byte of each frame the board receives is NOT(XOR of the bytes before it). Floats are 32-bit IEEE.

| ID | Direction | Content |
|---|---|---|
| `0x101`, 16 bytes | command, at least every 50 ms or the drive faults | `[0]` bit 0 enable, bit 1 clear fault; `[1]` sequence; `[2]` mode 0 torque, 1 speed, 2 position; `[4..7]` target: A, rad/s or rad at the joint; `[8..11]` extra current (A), used only in speed and position mode, e.g. gravity compensation; in torque mode add it to the target |
| `0x201`, 8 bytes | settings, only while the bridge is off | `[0]` operation, `[1]` index, `[2..5]` value |
| `0x181`, 32 bytes | status, every 2 ms | state, sequence, faults (16 bit), iq, bus voltage, temperature, motor speed, F/T counter (unsigned 16 bit, wraps), 6 × 24-bit raw bridge |
| `0x281`, 48 bytes | status, every 4 ms | flags (bit 0 joint encoder ok, 1 F/T ok, 2 aligned, 3 tare running, 4 motor encoder ok; also valid in the fault state), settings counter, settings result (1 done, 2 refused), mode, joint position, motor speed, profile position, Fx Fy Fz Tx Ty Tz |

Settings operations: 1 F/T zero, 2 F/T matrix element (index 0–35, row by row), 3 joint zero here, 4 save to flash,
5 forget the alignment, 6 parameter (index: 0 gear, 1 kp position, 2 kp speed, 3 ki speed, 4 max speed, 5 max acceleration,
6 and 7 soft limits, 8 max following error).

After a reset or a fault, the master must send "off" once before "on" is accepted.
After a CAN bus-off the node rejoins the bus by itself; a running drive has faulted on the command timeout by then and needs "off" + "clear".
Before the first position command, read the joint position: the target is absolute and the joint moves to it.

## Alignment
**The first enable without a saved alignment moves the motor**: the brake opens and the rotor turns up to one pole pair. Do it with no load that
can fall. The firmware checks that the rotor follows; a closed brake, a wrong pole count or swapped motor wires give fault 8192.
Then send operation 4 (save). Later starts go straight to run. **Repeat it (operation 5, enable, operation 4) whenever the motor,
its wires or its encoder magnet are changed**; a wrong saved angle can make the motor run the wrong way.

## Force/torque calibration
Zero the unloaded sensor (operation 1). Apply at least 6 independent known loads, solve the 6 × 6 matrix on a PC by least squares, send
the 36 numbers (operation 2) and save. Until then the reported forces are plain bridge ratios, not newtons.

## Not included
Field weakening, cogging and friction compensation, coordination of several joints, and any certified safety function. The STO inputs
and the external watchdog are hardware; everything else here is ordinary software.
