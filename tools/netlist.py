"""
JCB-1 single source of truth: every component, its symbol, footprint, PCB region
and pin -> net connections. gen_sch.py and gen_pcb.py both read this file.

Pins may be given by number ("5") or by pin name ("VDD"); a name that appears on
several pins connects all of them. Any pin not listed becomes a no-connect.
Pin numbers of the three custom symbols (DRV8353RS, AS5047P, TPS3431) come from
TI SLVSDY6A, ams AS5047P v2-00 and TI SNVSB66A pin tables.
"""

COMPONENTS = []


def part(ref, lib_id, value, footprint, region, conns, mpn="", dnp=False):
    COMPONENTS.append(dict(ref=ref, lib_id=lib_id, value=value, footprint=footprint,
                           region=region, conns=conns, mpn=mpn, dnp=dnp))


# ---------- passive helpers ----------
R0603 = "Resistor_SMD:R_0603_1608Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
C0805 = "Capacitor_SMD:C_0805_2012Metric"
C1210 = "Capacitor_SMD:C_1210_3225Metric"


def R(ref, val, a, b, region, fp=R0603, mpn=""):
    part(ref, "Device:R", val, fp, region, {"1": a, "2": b}, mpn)


def C(ref, val, a, b, region, fp=C0603, mpn=""):
    part(ref, "Device:C", val, fp, region, {"1": a, "2": b}, mpn)


FET = "Package_TO_SOT_SMD:TDSON-8-1"  # KiCad's own footprint for the CSD19532Q5B symbol (SON 5x6)

# ======================= POWER ENTRY  (region PWR, PGND) =======================
part("J1", "Connector_Generic:Conn_01x02", "VBUS_IN", "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-3-2-5.08_1x02_P5.08mm_Horizontal",
     "PWR", {"1": "VIN_N", "2": "VIN"}, "Phoenix Contact 1711725")   # 24 A per pole; was Micro-Fit 3.0 (~8.5 A)
part("D1", "Device:D_TVS", "5.0SMDJ48A", "Diode_SMD:D_SMC", "PWR", {"1": "VIN", "2": "PGND"},
     "Littelfuse 5.0SMDJ48A")   # 77.4 V at 64.7 A (5 kW part: lower clamp at a given surge than the 3 kW one)
# Reverse-polarity protection: two FETs in the supply return, source on the board side. Right polarity: the body diodes conduct,
# then R60 lifts the gates to D7's 15 V. Reversed: gates at 0 V, body diodes block, VDS = supply voltage (100 V parts).
for ref in ("Q11", "Q12"):
    part(ref, "Transistor_FET:CSD19532Q5B", "CSD19532Q5B", FET, "PWR",
         {"D": "VIN_N", "S": "PGND", "G": "RP_GATE"}, "TI CSD19532Q5B")
R("R60", "47k", "VIN", "RP_GATE", "PWR")
part("D7", "Diode:BZT52Bxx", "15V", "Diode_SMD:D_SOD-123", "PWR", {"K": "RP_GATE", "A": "PGND"}, "Diodes BZT52C15-7-F")
part("U2", "Power_Management:LM5069MM-2", "LM5069MM-2", "Package_SO:MSOP-10_3x3mm_P0.5mm", "PWR",
     {"SENSE": "VSNS", "VIN": "VIN", "UVLO": "HS_UVLO", "OVLO": "HS_OVLO", "GND": "PGND", "TIMER": "HS_TIMER",
      "PWR": "HS_PWR", "PGD": "PGOOD", "OUT": "VBUS", "GATE": "HS_GATE"}, "TI LM5069MM-2/NOPB")
R("RSNS1", "2m", "VIN", "VSNS", "PWR", "Resistor_SMD:R_2512_6332Metric", "Vishay WSL25122L000FEA")
part("Q7", "Transistor_FET:CSD19532Q5B", "CSD19532Q5B", FET, "PWR",
     {"D": "VSNS", "S": "VBUS", "G": "HS_GATE_F"}, "TI CSD19532Q5B")
R("R4", "10", "HS_GATE", "HS_GATE_F", "PWR")
# second pass FET in parallel: a quarter of the conduction loss in each. SOA is still checked for ONE FET.
part("Q9", "Transistor_FET:CSD19532Q5B", "CSD19532Q5B", FET, "PWR",
     {"D": "VSNS", "S": "VBUS", "G": "HS_GATE_F2"}, "TI CSD19532Q5B")
R("R58", "10", "HS_GATE", "HS_GATE_F2", "PWR")
# dv/dt start-up (LM5069 datasheet fig. 29): C80 sets the ramp, 16 uA / 47 nF = 340 V/s, about 0.14 A of inrush.
# D6 keeps C80 from holding the gate up during a fault; Q10 empties it when the gate falls.
part("D6", "Diode:1N4148W", "1N4148W", "Diode_SMD:D_SOD-123", "PWR", {"K": "HS_DVDT", "A": "HS_GATE"}, "Diodes 1N4148W-7-F")
C("C80", "47n/100V", "HS_DVDT", "PGND", "PWR", C0805, "Murata GRM21BR72A473KA01L")
part("Q10", "Transistor_BJT:MMBTA92", "MMBTA92", "Package_TO_SOT_SMD:SOT-23", "PWR",
     {"E": "HS_DVDT", "B": "HS_GATE", "C": "HS_DIS"}, "onsemi MMBTA92LT1G")
R("R59", "1k", "HS_DIS", "PGND", "PWR")
R("R5", "120k", "VIN", "HS_UVLO", "PWR")
R("R6", "19.6k", "HS_UVLO", "PGND", "PWR")
R("R7", "200k", "VIN", "HS_OVLO", "PWR")
R("R8", "9.53k", "HS_OVLO", "PGND", "PWR")
R("R9", "24k", "HS_PWR", "PGND", "PWR")
C("C9", "10n", "HS_TIMER", "PGND", "PWR")
R("R10", "10k", "PGOOD", "+3V3D", "PWR")
C("C10", "100n/100V", "VIN", "PGND", "PWR", C0805)
BULK = ("C1", "C2", "C74", "C75", "C76", "C77", "C78", "C79")
for ref in BULK:                                  # 8 x 1.7 A ripple (100 kHz) = 13.6 A; worst case needs 9.7 A
    part(ref, "Device:C_Polarized", "47u/80V", "Capacitor_SMD:CP_Elec_10x10.5", "PWR",
         {"1": "VBUS", "2": "PGND"}, "Panasonic EEH-ZA1K470P")
for i in range(3, 9):
    C(f"C{i}", "2u2/100V", "VBUS", "PGND", "INV", C1210, "Murata GRM32ER72A225KA35L")

# ======================= INVERTER  (region INV, PGND) =======================
for ph, hs, ls, rs, rgh, rgl in (("A", "Q1", "Q2", "R1", "R11", "R12"),
                                 ("B", "Q3", "Q4", "R2", "R13", "R14"),
                                 ("C", "Q5", "Q6", "R3", "R15", "R16")):
    part(hs, "Transistor_FET:CSD19532Q5B", "CSD19532Q5B", FET, "INV",
         {"D": "VBUS", "S": f"PH_{ph}", "G": f"G_{ph}H"}, "TI CSD19532Q5B")
    part(ls, "Transistor_FET:CSD19532Q5B", "CSD19532Q5B", FET, "INV",
         {"D": f"PH_{ph}", "S": f"SRC_{ph}", "G": f"G_{ph}L"}, "TI CSD19532Q5B")
    R(rs, "2m", f"SRC_{ph}", "PGND", "INV", "Resistor_SMD:R_2512_6332Metric", "Vishay WSL25122L000FEA")
    R(rgh, "4.7", f"GH{ph}", f"G_{ph}H", "INV")
    R(rgl, "4.7", f"GL{ph}", f"G_{ph}L", "INV")
part("J2", "Connector_Generic:Conn_01x03", "MOTOR_UVW", "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-3-3-5.08_1x03_P5.08mm_Horizontal",
     "INV", {"1": "PH_A", "2": "PH_B", "3": "PH_C"}, "Phoenix Contact 1711738")   # 24 A per pole; pin order = pour order west to east
part("RT1", "Device:Thermistor_NTC", "10k NTC", R0603, "INV", {"1": "NTC_SNS", "2": "AGND"}, "Murata NCP18XH103F03RB")

# ======================= GATE DRIVER + BUCK  (region DRV) =======================
part("U3", "JCB:DRV8353RS", "DRV8353RS",
     "Package_DFN_QFN:Texas_RGZ0048A_VQFN-48-1EP_7x7mm_P0.5mm_EP5.15x5.15mm_ThermalVias", "DRV",
     {"1": "PGND", "2": "VGLS", "3": "CPL", "4": "CPH", "5": "VBUS", "6": "VBUS", "7": "VCP",
      "8": "GHA", "9": "PH_A", "10": "GLA", "11": "SRC_A", "12": "PGND", "13": "PGND", "14": "SRC_B",
      "15": "GLB", "16": "PH_B", "17": "GHB", "18": "GHC", "19": "PH_C", "20": "GLC", "21": "SRC_C",
      "22": "PGND", "23": "SOC", "24": "SOB", "25": "SOA", "26": "+3V3A", "27": "AGND", "28": "nFAULT",
      "29": "SPI1_MISO", "30": "SPI1_MOSI", "31": "SPI1_SCK", "32": "CS_DRV", "33": "DRV_EN",
      "34": "PWM_AH", "35": "PWM_AL", "36": "PWM_BH", "37": "PWM_BL", "38": "PWM_CH", "39": "PWM_CL",
      "40": "DRV_DVDD", "41": "GND", "42": "BUCK_SW", "43": "VBUS", "44": "BUCK_VCC", "45": "BUCK_BST",
      "46": "BUCK_RCL", "47": "BUCK_RT", "48": "BUCK_FB", "49": "PGND"}, "TI DRV8353RSRGZR")
C("C11", "1u/16V", "VGLS", "PGND", "DRV")
C("C12", "47n/100V", "CPH", "CPL", "DRV", C0805)
C("C13", "1u/100V", "VCP", "VBUS", "DRV", C0805)
C("C14", "100n/100V", "VBUS", "PGND", "DRV", C0805)
C("C15", "10u/100V", "VBUS", "PGND", "DRV", C1210)
C("C16", "100n", "+3V3A", "AGND", "DRV")
C("C17", "1u", "DRV_DVDD", "GND", "DRV")
C("C18", "470n/16V", "BUCK_VCC", "PGND", "DRV")
C("C19", "10n", "BUCK_BST", "BUCK_SW", "DRV")
C("C20", "100n/100V", "VBUS", "PGND", "DRV", C0805)
R("R17", "100k", "BUCK_RCL", "PGND", "DRV")
R("R18", "220k", "BUCK_RT", "VBUS", "DRV")
R("R19", "10k", "+5V", "BUCK_FB", "DRV")
R("R20", "10k", "BUCK_FB", "PGND", "DRV")
part("L1", "Device:L", "47u", "Inductor_SMD:L_Bourns_SRR1260", "DRV", {"1": "BUCK_SW", "2": "+5V"}, "Bourns SRR1260-470M")
part("D4", "Device:D_Schottky", "STPS1H100A", "Diode_SMD:D_SMA", "DRV", {"1": "BUCK_SW", "2": "PGND"}, "ST STPS1H100A")
C("C21", "22u/10V", "+5V", "PGND", "DRV", C0805)
C("C22", "22u/10V", "+5V", "PGND", "DRV", C0805)
R("R21", "10k", "SPI1_MISO", "+3V3D", "DRV")
R("R22", "10k", "nFAULT", "+3V3D", "DRV")
R("R23", "100k", "DRV_EN", "GND", "DRV")
part("NT1", "Device:NetTie_2", "PGND-GND", "NetTie:NetTie-2_SMD_Pad2.0mm", "DRV", {"1": "PGND", "2": "GND"})
part("NT2", "Device:NetTie_2", "AGND-GND", "NetTie:NetTie-2_SMD_Pad0.5mm", "DRV", {"1": "AGND", "2": "GND"})

# ======================= LOGIC POWER + MCU  (region LOGIC, GND) =======================
part("U4", "Regulator_Linear:TPS7A20xxxDBV", "TPS7A2033", "Package_TO_SOT_SMD:SOT-23-5", "LOGIC",
     {"IN": "+5V", "EN": "+5V", "OUT": "+3V3D", "GND": "GND"}, "TI TPS7A2033PDBVR")
part("FB1", "Device:FerriteBead_Small", "600R@100M", "Inductor_SMD:L_0603_1608Metric", "LOGIC",
     {"1": "+5V", "2": "+5V_A"}, "Murata BLM18KG601SN1D")
part("U5", "Regulator_Linear:TPS7A20xxxDBV", "TPS7A2033", "Package_TO_SOT_SMD:SOT-23-5", "LOGIC",
     {"IN": "+5V_A", "EN": "+5V_A", "OUT": "+3V3A", "GND": "AGND"}, "TI TPS7A2033PDBVR")
C("C23", "1u", "+5V", "GND", "LOGIC")
C("C24", "1u", "+3V3D", "GND", "LOGIC")
C("C25", "1u", "+5V_A", "AGND", "LOGIC")
C("C26", "1u", "+3V3A", "AGND", "LOGIC")

part("U1", "MCU_ST_STM32G4:STM32G474RETx", "STM32G474RET6", "Package_QFP:LQFP-64_10x10mm_P0.5mm", "LOGIC",
     {"VDD": "+3V3D", "VSS": "GND", "VBAT": "+3V3D", "VDDA": "+3V3A", "VREF+": "+3V3A", "VSSA": "AGND",
      "PF0": "HSE_IN", "PF1": "HSE_OUT", "PG10": "NRST", "PB8": "BOOT0",
      "PA8": "PWM_AH", "PA9": "PWM_BH", "PA10": "PWM_CH", "PA7": "PWM_AL", "PB0": "PWM_BL", "PB1": "PWM_CL",
      "PA0": "ISNS_A", "PA1": "ISNS_B", "PA2": "ISNS_C", "PC0": "VBUS_SNS", "PC1": "NTC_SNS",
      "PB3": "SPI1_SCK", "PB4": "SPI1_MISO", "PB5": "SPI1_MOSI", "PA4": "CS_DRV", "PC4": "CS_ENC",
      "PB13": "BISS_MA", "PB14": "BISS_SLO",
      "PC10": "SPI3_SCK", "PC11": "SPI3_MISO", "PC12": "SPI3_MOSI", "PA15": "CS_ADC", "PC6": "ADC_DRDY",
      "PC7": "ADC_CLKIN", "PC8": "ADC_nRESET",
      "PA11": "CAN_RXD", "PA12": "CAN_TXD", "PC9": "CAN_EN",
      "PB10": "WD_EN", "PB11": "nFAULT", "PB12": "DRV_EN", "PB6": "BRAKE_EN", "PB7": "WDI",
      "PC13": "STO_A_OK", "PC14": "STO_B_OK", "PC5": "PGOOD", "PB9": "LED_STAT",
      "PA13": "SWDIO", "PA14": "SWCLK"}, "ST STM32G474RET6")
for i, n in enumerate(range(27, 31)):
    C(f"C{n}", "100n", "+3V3D", "GND", "LOGIC")
C("C31", "4u7", "+3V3D", "GND", "LOGIC")
C("C32", "100n", "+3V3A", "AGND", "LOGIC")
C("C33", "1u", "+3V3A", "AGND", "LOGIC")
C("C34", "100n", "NRST", "GND", "LOGIC")
R("R24", "10k", "BOOT0", "GND", "LOGIC")
part("Y1", "Device:Crystal_GND24", "24MHz", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", "LOGIC",
     {"1": "HSE_IN", "3": "HSE_OUT", "2": "GND", "4": "GND"}, "Abracon ABM8-24.000MHZ-B2-T")
C("C35", "10p", "HSE_IN", "GND", "LOGIC")
C("C36", "10p", "HSE_OUT", "GND", "LOGIC")
part("J7", "Connector:TC2050", "SWD", "Connector:Tag-Connect_TC2050-IDC-NL_2x05_P1.27mm_Vertical", "LOGIC",
     {"1": "+3V3D", "2": "SWDIO", "3": "GND", "4": "SWCLK", "5": "GND", "9": "GND", "10": "NRST"}, "Tag-Connect TC2050-IDC-NL")
R("R25", "1k", "LED_STAT", "LED_A", "LOGIC")
part("D5", "Device:LED", "GREEN", "LED_SMD:LED_0603_1608Metric", "LOGIC", {"1": "GND", "2": "LED_A"})
# current-sense RC filters and analog dividers
for ph in "ABC":
    R(f"R{26 + 'ABC'.index(ph)}", "100", f"SO{ph}", f"ISNS_{ph}", "LOGIC")
    C(f"C{37 + 'ABC'.index(ph)}", "1n", f"ISNS_{ph}", "AGND", "LOGIC")
R("R29", "95.3k", "VBUS", "VBUS_SNS", "LOGIC")
R("R30", "4.99k", "VBUS_SNS", "AGND", "LOGIC")
C("C40", "10n", "VBUS_SNS", "AGND", "LOGIC")
R("R31", "10k", "+3V3A", "NTC_SNS", "LOGIC")
C("C41", "10n", "NTC_SNS", "AGND", "LOGIC")

# ======================= SAFETY CHAIN  (region LOGIC / FIELD) =======================
part("U10", "JCB:TPS3431", "TPS3431S", "Package_DFN_QFN:Texas_DRB0008A", "LOGIC",
     {"1": "+3V3D", "2": "WD_CWD", "3": "WD_EN", "4": "GND", "5": "+3V3D", "6": "WDI", "7": "NRST", "9": "GND"},
     "TI TPS3431SDRBR")
R("R32", "10k", "WD_CWD", "+3V3D", "LOGIC")
C("C42", "100n", "+3V3D", "GND", "LOGIC")
part("U11", "74xGxx:74LVC1G11", "74LVC1G11", "Package_TO_SOT_SMD:SOT-23-6", "LOGIC",
     {"1": "STO_A_OK", "3": "STO_B_OK", "6": "NRST", "4": "DRV_EN", "5": "+3V3D", "2": "GND"}, "TI SN74LVC1G11DBVR")
C("C43", "100n", "+3V3D", "GND", "LOGIC")
for ch, u, rt, rs, cin, cvcc in (("A", "U12", "R33", "R34", "C44", "C45"), ("B", "U13", "R35", "R36", "C46", "C47")):
    part(u, "Isolator:ISO1211", "ISO1211", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", f"ISO_STO_{ch}",
         {"VCC1": "+3V3D", "EN": "+3V3D", "OUT": f"STO_{ch}_OK", "GND1": "GND", "SUB": "GND_FIELD",
          "FGND": "GND_FIELD", "IN": f"STO_{ch}_IN", "SENSE": f"STO_{ch}_SNS"}, "TI ISO1211DR")
    R(rt, "1k", f"STO_{ch}_24V", f"STO_{ch}_SNS", "FIELD")
    R(rs, "562", f"STO_{ch}_SNS", f"STO_{ch}_IN", "FIELD")
    C(cin, "10n/100V", f"STO_{ch}_24V", "GND_FIELD", "FIELD", C0805)
    C(cvcc, "100n", "+3V3D", "GND", "LOGIC")
part("J8", "Connector_Generic_MountingPin:Conn_01x04_MountingPin", "STO_24V",
     "Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal", "FIELD",
     {"1": "STO_A_24V", "2": "STO_B_24V", "3": "GND_FIELD", "4": "GND_FIELD", "MP": "GND_FIELD"}, "JST SM04B-GHS-TB")

# ======================= ENCODERS + BRAKE  (region ENC) =======================
part("U6", "JCB:AS5047P", "AS5047P", "Package_SO:TSSOP-14_4.4x5mm_P0.65mm", "ENC",
     {"1": "CS_ENC", "2": "SPI1_SCK", "3": "ENC_MISO", "4": "SPI1_MOSI", "5": "GND",
      "11": "+3V3D", "12": "+3V3D", "13": "GND"}, "ams AS5047P-ATSM")
C("C48", "100n", "+3V3D", "GND", "ENC")
R("R57", "33", "ENC_MISO", "SPI1_MISO", "ENC")
C("C49", "1u", "+3V3D", "GND", "ENC")
part("U7", "Interface_UART:THVD1450D", "THVD1450 (MA tx)", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "ENC",
     {"~{RE}": "+3V3D", "DE": "+3V3D", "DI": "BISS_MA", "GND": "GND", "A": "MA_P", "B": "MA_N", "VCC": "+3V3D"},
     "TI THVD1450DR")
part("U8", "Interface_UART:THVD1450D", "THVD1450 (SLO rx)", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "ENC",
     {"RO": "BISS_SLO", "~{RE}": "GND", "DE": "GND", "DI": "GND", "GND": "GND", "A": "SLO_P", "B": "SLO_N",
      "VCC": "+3V3D"}, "TI THVD1450DR")
C("C50", "100n", "+3V3D", "GND", "ENC")
C("C51", "100n", "+3V3D", "GND", "ENC")
R("R37", "120", "SLO_P", "SLO_N", "ENC")
part("F1", "Device:Polyfuse", "200mA", "Fuse:Fuse_1206_3216Metric", "ENC", {"1": "+5V", "2": "+5V_ENC"}, "Bourns MF-NSMF020-2")
part("J4", "Connector_Generic_MountingPin:Conn_01x06_MountingPin", "JOINT_ENC",
     "Connector_JST:JST_GH_SM06B-GHS-TB_1x06-1MP_P1.25mm_Horizontal", "ENC",
     {"1": "+5V_ENC", "2": "GND", "3": "MA_P", "4": "MA_N", "5": "SLO_P", "6": "SLO_N", "MP": "GND"}, "JST SM06B-GHS-TB")
part("Q8", "Transistor_FET:Q_NMOS_GSD", "DMN6140L", "Package_TO_SOT_SMD:SOT-23", "ENC",
     {"1": "BRAKE_G", "2": "PGND", "3": "BRAKE_N"}, "Diodes DMN6140L-7")
R("R38", "100", "BRAKE_EN", "BRAKE_G", "ENC")
R("R39", "100k", "BRAKE_G", "PGND", "ENC")
part("D3", "Device:D_Schottky", "STPS1H100A", "Diode_SMD:D_SMA", "ENC", {"1": "VBUS", "2": "BRAKE_N"}, "ST STPS1H100A")
part("J6", "Connector_Generic_MountingPin:Conn_01x04_MountingPin", "BRAKE",
     "Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal", "ENC",
     {"1": "VBUS", "2": "VBUS", "3": "BRAKE_N", "4": "BRAKE_N", "MP": "PGND"}, "JST SM04B-GHS-TB")

# ======================= F/T ACQUISITION  (region FT, AGND) =======================
adc = {"AGND": "AGND", "AVDD": "+3V3A", "DVDD": "+3V3D", "DGND": "GND", "CAP": "ADC_CAP",
       "~{SYNC}/~{RESET}": "ADC_nRESET", "~{CS}": "CS_ADC", "~{DRDY}": "ADC_DRDY", "SCLK": "SPI3_SCK",
       "DOUT": "SPI3_MISO", "DIN": "SPI3_MOSI", "XTAL1/CLKIN": "ADC_CLKIN"}
for ch in range(6):
    adc[f"AIN{ch}P"] = f"AIN{ch}P"
    adc[f"AIN{ch}N"] = f"AIN{ch}N"
adc.update({"AIN6P": "AGND", "AIN6N": "AGND", "AIN7P": "VEXC_MON", "AIN7N": "AGND"})
part("U9", "Analog_ADC:ADS131M08xPBS", "ADS131M08", "Package_QFP:TQFP-32_5x5mm_P0.5mm", "FT", adc, "TI ADS131M08IPBSR")
C("C52", "220n", "ADC_CAP", "GND", "FT")
C("C53", "100n", "+3V3A", "AGND", "FT")
C("C54", "1u", "+3V3A", "AGND", "FT")
C("C55", "100n", "+3V3D", "GND", "FT")
rn, cn = 40, 56
for ch in range(6):
    R(f"R{rn}", "1k", f"BR{ch}P", f"AIN{ch}P", "FT"); rn += 1
    R(f"R{rn}", "1k", f"BR{ch}N", f"AIN{ch}N", "FT"); rn += 1
    C(f"C{cn}", "10n C0G", f"AIN{ch}P", f"AIN{ch}N", "FT"); cn += 1
R("R52", "20k", "VEXC", "VEXC_MON", "FT")
R("R53", "10k", "VEXC_MON", "AGND", "FT")
part("U14", "Reference_Voltage:REF5025AD", "REF5025", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "FT",
     {"Vin": "+5V_A", "GND": "AGND", "Vout": "VREF_2V5", "Trim/NR": "REF_NR"}, "TI REF5025AIDR")
C("C62", "1u", "+5V_A", "AGND", "FT")
C("C63", "1u", "REF_NR", "AGND", "FT")
C("C64", "10u", "VREF_2V5", "AGND", "FT", C0805)
part("U16", "Amplifier_Operational:OPA197xDBV", "OPA197", "Package_TO_SOT_SMD:SOT-23-5", "FT",
     {"+": "VREF_2V5", "-": "VEXC", "1": "VEXC", "V+": "+5V_A", "V-": "AGND"}, "TI OPA197IDBVR")
C("C65", "100n", "+5V_A", "AGND", "FT")
C("C66", "10u", "VEXC", "AGND", "FT", C0805)
for jref, chans in (("J5", (0, 1, 2)), ("J9", (3, 4, 5))):
    m = {"1": "VEXC", "2": "AGND", "MP": "AGND"}
    for k, ch in enumerate(chans):
        m[str(3 + 2 * k)] = f"BR{ch}P"
        m[str(4 + 2 * k)] = f"BR{ch}N"
    part(jref, "Connector_Generic_MountingPin:Conn_01x08_MountingPin", "FT_BRIDGES_" + ("A" if jref == "J5" else "B"),
         "Connector_JST:JST_GH_SM08B-GHS-TB_1x08-1MP_P1.25mm_Horizontal", "FT", m, "JST SM08B-GHS-TB")

# ======================= ISOLATED CAN-FD  (region ISO_CAN / CAN) =======================
part("U15", "Interface_CAN_LIN:ISOW1044", "ISOW1044", "Package_SO:SOIC-20W_7.5x12.8mm_P1.27mm", "ISO_CAN",
     {"VIO": "+3V3D", "IN": "GND", "TXD": "CAN_TXD", "STB": "GND", "RXD": "CAN_RXD", "GNDIO": "GND",
      "EN/FLT": "CAN_EN", "VDD": "+5V", "GND1": "GND", "GND2": "GND_ISO_RAW", "VISOOUT": "VISO_RAW",
      "VSIN": "VISO", "GISOIN": "GND_ISO", "CANL": "CANL", "CANH": "CANH", "VISOIN": "VISO"}, "TI ISOW1044DFMR")
R("R54", "10k", "CAN_EN", "+3V3D", "LOGIC")
C("C67", "100n", "+3V3D", "GND", "LOGIC")
C("C68", "10u", "+5V", "GND", "LOGIC", C0805)
C("C69", "100n", "+5V", "GND", "LOGIC")
part("FB2", "Device:FerriteBead_Small", "BLM15", "Inductor_SMD:L_0603_1608Metric", "CAN",
     {"1": "VISO_RAW", "2": "VISO"}, "Murata BLM18KG601SN1D")
part("FB3", "Device:FerriteBead_Small", "BLM15", "Inductor_SMD:L_0603_1608Metric", "CAN",
     {"1": "GND_ISO_RAW", "2": "GND_ISO"}, "Murata BLM18KG601SN1D")
C("C70", "10u", "VISO", "GND_ISO", "CAN", C0805)
C("C71", "100n", "VISO", "GND_ISO", "CAN")
C("C72", "100n", "VISO_RAW", "GND_ISO_RAW", "CAN")
part("JP1", "Jumper:SolderJumper_2_Open", "TERM", "Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm", "CAN",
     {"1": "CANH", "2": "CAN_TH"})
R("R55", "60.4", "CAN_TH", "CAN_MID", "CAN")
R("R56", "60.4", "CAN_MID", "CANL", "CAN")
C("C73", "4n7", "CAN_MID", "GND_ISO", "CAN")
for jref in ("J3", "J10"):
    part(jref, "Connector_Generic_MountingPin:Conn_01x04_MountingPin", "CAN_" + ("A" if jref == "J3" else "B"),
         "Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal", "CAN",
         {"1": "CANH", "2": "CANL", "3": "GND_ISO", "4": "GND_ISO", "MP": "GND_ISO"}, "JST SM04B-GHS-TB")

# ======================= MECHANICAL =======================
for i in range(1, 7):                             # H5/H6: heatsink under the bridge
    part(f"H{i}", "Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3", "HOLE", {})

# Nets that need a PWR_FLAG (driven only by passives / connectors)
PWR_FLAGS = ["VIN", "PGND", "GND", "AGND", "+5V", "VBUS", "GND_ISO", "GND_FIELD", "+5V_A", "+5V_ENC",
             "VISO"]
