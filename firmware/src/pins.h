/* JCB-1 pin map: the only place in the firmware that names MCU pins. Must match tools/netlist.py (U1);
   tools/check_pins.py compares the two. Format: P(net, port, pin, mode, AF)  mode: I input, U input+pull-up, O output,
   A alternate, N analog */
#define PIN_MAP(P) \
  P(PWM_AH, A, 8, A, 6)   P(PWM_BH, A, 9, A, 6)   P(PWM_CH, A, 10, A, 6) \
  P(PWM_AL, A, 7, A, 6)   P(PWM_BL, B, 0, A, 6)   P(PWM_CL, B, 1, A, 6) \
  P(ISNS_A, A, 0, N, 0)   P(ISNS_B, A, 1, N, 0)   P(ISNS_C, A, 2, N, 0) \
  P(VBUS_SNS, C, 0, N, 0) P(NTC_SNS, C, 1, N, 0) \
  P(SPI1_SCK, B, 3, A, 5) P(SPI1_MISO, B, 4, A, 5) P(SPI1_MOSI, B, 5, A, 5) \
  P(CS_DRV, A, 4, O, 0)   P(CS_ENC, C, 4, O, 0) \
  P(BISS_MA, B, 13, A, 5) P(BISS_SLO, B, 14, A, 5) \
  P(SPI3_SCK, C, 10, A, 6) P(SPI3_MISO, C, 11, A, 6) P(SPI3_MOSI, C, 12, A, 6) \
  P(CS_ADC, A, 15, O, 0)  P(ADC_DRDY, C, 6, I, 0) P(ADC_CLKIN, C, 7, A, 4) P(ADC_nRESET, C, 8, O, 0) \
  P(CAN_RXD, A, 11, A, 9) P(CAN_TXD, A, 12, A, 9) P(CAN_EN, C, 9, I, 0) \
  P(WD_EN, B, 10, O, 0)   P(WDI, B, 7, O, 0) \
  P(nFAULT, B, 11, U, 0)  P(DRV_EN, B, 12, A, 6) \
  P(BRAKE_EN, B, 6, O, 0) P(LED_STAT, B, 9, O, 0) \
  P(STO_A_OK, C, 13, I, 0) P(STO_B_OK, C, 14, I, 0) P(PGOOD, C, 5, I, 0)
