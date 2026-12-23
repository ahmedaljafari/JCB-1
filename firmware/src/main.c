/* JCB-1 joint controller: 20 kHz FOC current loop, trips, CAN-FD torque commands.
   Bench firmware for bring-up. PWM is off at reset and stays off until STO, sensors and a valid command agree. */
#include "foc.h"
#include "motion.h"
#include "pins.h"
#include "proto.h"
#include "regs.h"
#include "safety.h"
#include "sensors.h"

/* ---- motor and node: set these for the motor on the bench ---- */
#define NODE_ID 1
#define POLE_PAIRS 7
#define MOTOR_R 0.20f            /* ohm, phase */
#define MOTOR_L 150e-6f          /* H, phase */
#define CURRENT_BW 6283.0f       /* rad/s: 1 kHz */
#define ALIGN_A 5.0f
#define JENC_BITS 19             /* position bits of the BiSS-C joint encoder */
#define JENC_DIR 1.0f            /* -1 if it counts against the motor */
/* ---- board ---- */
#define F_CPU 170000000u
#define F_PWM 20000u
#define ARR (F_CPU / (2u * F_PWM))
#define DT (1.0f / F_PWM)
#define A_PER_LSB (3.3f / 4096.0f / (20.0f * 0.002f))        /* CSA gain 20 V/V, 2 mOhm */
#define V_PER_LSB (3.3f / 4096.0f * (95.3f + 4.99f) / 4.99f)
#define TWO_PI 6.28318530718f

enum { PORT_A, PORT_B, PORT_C };
#define X(net, port, pin, mode, af) enum { net##_port = PORT_##port, net##_pin = pin };
PIN_MAP(X)
#undef X
#define SET(n) (R32(GPIO(n##_port) + 0x18) = 1u << n##_pin)
#define CLR(n) (R32(GPIO(n##_port) + 0x18) = 1u << (n##_pin + 16))
#define GET(n) ((R32(GPIO(n##_port) + 0x10) >> n##_pin) & 1u)

static foc_t foc;
static safety_t safe;
static volatile uint32_t ms, isr_count;
static volatile float mech_rad, align_e, iq_cmd, vbus_f, i_abs, iq_out, id_out, theta_offset, speed_rad;
static volatile bool pwm_on, aligning, enc_ok;
static volatile uint32_t enc_err, isr_trip;         /* isr_trip: F_* bits, cleared only once the state machine has them */
static float i_off[3] = {2048, 2048, 2048};
static cmd_t cmd;
static motion_t motion;
static settings_t set;
static float joint_pos, joint_raw, ft_r[6], ft_sum[6];
static bool joint_ok, ft_ok;
static uint32_t ft_tare_n;
static uint8_t set_count, set_result;                /* reported to the master: settings frames seen, last one 1 = done, 2 = refused */
static uint32_t cmd_ms;
static int32_t ft[8];
static uint32_t ft_count;

static void delay_us(uint32_t us) { for (volatile uint32_t n = us * (F_CPU / 1000000u / 8u); n; n--) {} }

static void gpio_cfg(int port, int pin, char mode, int af) {
  uint32_t g = GPIO(port), m = mode == 'A' ? 2u : mode == 'O' ? 1u : mode == 'N' ? 3u : 0u;
  R32(g + 0x20 + 4 * (pin / 8)) = (R32(g + 0x20 + 4 * (pin / 8)) & ~(15u << (4 * (pin % 8)))) | (uint32_t)af << (4 * (pin % 8));
  R32(g + 0x08) = (R32(g + 0x08) & ~(3u << 2 * pin)) | 2u << 2 * pin;                       /* fast edge rate */
  R32(g + 0x0C) = (R32(g + 0x0C) & ~(3u << 2 * pin)) | (mode == 'U' ? 1u : 0u) << 2 * pin;
  R32(g + 0x00) = (R32(g + 0x00) & ~(3u << 2 * pin)) | m << 2 * pin;
}

static void clock_init(void) {                       /* 24 MHz crystal / 6 x 85 / 2 = 170 MHz; PLLQ = 85 MHz for FDCAN */
  RCC_APB1ENR1 |= 1u << 28;
  (void)RCC_APB1ENR1;
  PWR_CR5 &= ~(1u << 8);                             /* range 1 boost */
  FLASH_ACR = (FLASH_ACR & ~15u) | 4u | 1u << 8 | 1u << 9 | 1u << 10;
  RCC_CR |= 1u << 16;
  while (!(RCC_CR & 1u << 17)) {}
  RCC_PLLCFGR = 3u | 5u << 4 | 85u << 8 | 1u << 20 | 1u << 21 | 1u << 24;
  RCC_CR |= 1u << 24;
  while (!(RCC_CR & 1u << 25)) {}
  RCC_CFGR = 8u << 4 | 3u;                           /* AHB / 2 while switching, as the boost range requires */
  while ((RCC_CFGR >> 2 & 3u) != 3u) {}
  delay_us(2);
  RCC_CFGR = 3u;
  RCC_CCIPR = (RCC_CCIPR & ~(3u << 24)) | 1u << 24;
  RCC_AHB2ENR |= 7u | 1u << 13;
  RCC_APB1ENR1 |= 1u << 14 | 1u << 15 | 1u << 25;
  RCC_APB2ENR |= 1u << 11 | 1u << 12 | 1u << 13;
  (void)RCC_APB2ENR;
}

static uint8_t spi8(uint32_t s, uint8_t v) {
  while (!(R32(s + 8) & 2u)) {}
  R8(s + 0x0C) = v;
  while (!(R32(s + 8) & 1u)) {}
  return R8(s + 0x0C);
}
static uint16_t spi16(uint32_t s, uint16_t v) { uint16_t h = spi8(s, (uint8_t)(v >> 8)); return (uint16_t)(h << 8 | spi8(s, (uint8_t)v)); }
static void spi_init(uint32_t s, uint32_t br) {      /* master, mode 1 (CPOL 0, CPHA 1), 8-bit frames */
  while (R32(s + 8) & 1u << 7) {}
  R32(s + 0) &= ~(1u << 6);
  R32(s + 4) = 7u << 8 | 1u << 12;
  R32(s + 0) = 1u | 1u << 2 | br << 3 | 1u << 8 | 1u << 9;
  R32(s + 0) |= 1u << 6;
}

/* ---- DRV8353RS (only before the control interrupt starts, or with PWM off: SPI1 is shared with the encoder) ---- */
static uint16_t drv_xfer(uint16_t w) { CLR(CS_DRV); delay_us(1); uint16_t r = spi16(SPI1, w); delay_us(1); SET(CS_DRV); delay_us(1); return r & 0x7FF; }
static const uint16_t DRV_CFG[][2] = {
  {2, 0x400},      /* 6x PWM; an overcurrent shuts down all three half-bridges */
  {3, 0x333},      /* high side 150/300 mA: Qgd 8.7 nC in about 58 ns */
  {4, 0x733},      /* low side the same, 4 us peak drive time */
  {5, 0x126},      /* latched OCP, 100 ns dead time, 4 us deglitch, VDS 0.3 V: 34 A hot FET, 75 A cold typical */
  {6, 0x280},      /* CSA on the shunt, VREF/2, 20 V/V, sense trip 0.25 V */
};
static bool drv_setup(void) {
  bool ok = true;
  spi_init(SPI1, 7);                                 /* 0.66 MHz: SDO is open drain with 10 k (R21), too slow for 5 MHz */
  drv_xfer(drv_write(2, 0x401));                     /* CLR_FLT: clears a latched overcurrent */
  for (unsigned i = 0; i < sizeof DRV_CFG / sizeof *DRV_CFG; i++) {
    drv_xfer(drv_write((uint8_t)DRV_CFG[i][0], DRV_CFG[i][1]));
    ok &= drv_xfer(drv_read((uint8_t)DRV_CFG[i][0])) == DRV_CFG[i][1];
  }
  spi_init(SPI1, 4);
  return ok;
}

static void tim_init(void) {
  R32(TIM1 + 0x00) = 1u << 5 | 1u << 7;              /* centre aligned, ARR preload */
  R32(TIM1 + 0x2C) = ARR;
  R32(TIM1 + 0x30) = 1;                              /* one update per PWM period */
  R32(TIM1 + 0x18) = 6u << 4 | 1u << 3 | 6u << 12 | 1u << 11;
  R32(TIM1 + 0x1C) = 6u << 4 | 1u << 3 | 7u << 12;   /* CH3 PWM 1; CH4 PWM 2: rises just before the counter peak */
  R32(TIM1 + 0x40) = ARR - 120;                      /* sample 0.7 us before mid-low-side: ripple-free point */
  R32(TIM1 + 0x34) = R32(TIM1 + 0x38) = R32(TIM1 + 0x3C) = ARR / 2;
  R32(TIM1 + 0x04) = 7u << 4;                        /* OC4REF -> TRGO -> ADC */
  R32(TIM1 + 0x20) = 0x555;                          /* CH1..3 and complements */
  R32(TIM1 + 0x44) = 17u | 1u << 10 | 1u << 11 | 1u << 12;     /* 100 ns dead time; break on PB12 = DRV_EN low (BKP = 0: active low) */
  R32(TIM1 + 0x14) = 1;
  R32(TIM1 + 0x00) |= 1;
  /* TIM8_CH2: 170 MHz / 21 = 8.095 MHz clock for the ADS131M08 */
  R32(TIM8 + 0x2C) = 20;
  R32(TIM8 + 0x38) = 10;
  R32(TIM8 + 0x18) = 6u << 12 | 1u << 11;
  R32(TIM8 + 0x20) = 1u << 4;
  R32(TIM8 + 0x44) = 1u << 15;
  R32(TIM8 + 0x14) = 1;
  R32(TIM8 + 0x00) = 1;
}
static void pwm_gate(bool on) { if (on) R32(TIM1 + 0x44) |= 1u << 15; else R32(TIM1 + 0x44) &= ~(1u << 15); pwm_on = on; }

static void adc_start(uint32_t a) {
  R32(a + 8) = 0;                                    /* leave deep power-down, regulator on */
  R32(a + 8) = 1u << 28;
  delay_us(30);
  R32(a + 8) |= 1u << 31;
  while (R32(a + 8) & 1u << 31) {}
  delay_us(2);
  R32(a) = 1;
  R32(a + 8) = 1u << 28 | 1u;
  while (!(R32(a) & 1u)) {}
}
static void adc_init(void) {
  ADC12_CCR = 3u << 16;                              /* HCLK / 4 = 42.5 MHz */
  adc_start(ADC1);
  adc_start(ADC2);
  R32(ADC1 + 0x14) = 1u << 3 | 1u << 6 | 1u << 9 | 1u << 18;                /* 6.5 cycles on IN1, IN2, IN3, IN6 */
  R32(ADC1 + 0x4C) = 3u | 0u << 2 | 1u << 7 | 1u << 9 | 2u << 15 | 3u << 21 | 6u << 27;      /* A, B, C, VBUS on TIM1_TRGO */
  R32(ADC2 + 0x14) = 5u << 21;                       /* NTC on IN7, slow */
  R32(ADC2 + 0x30) = 7u << 6;
  R32(ADC1 + 0x04) = 1u << 6;
  R32(ADC1 + 8) = 1u << 28 | 1u << 3;
  NVIC_IPR(18) = 0x10;
  NVIC_ISER0 = 1u << 18;
}

void adc1_2_isr(void) {                              /* 20 kHz */
  static float th_prev;
  static uint16_t bad;
  R32(ADC1) = 1u << 6;
  float i[3], mx = 0;
  for (int k = 0; k < 3; k++) {
    i[k] = ((float)R32(ADC1 + 0x80 + 4 * k) - i_off[k]) * A_PER_LSB;
    float a = i[k] < 0 ? -i[k] : i[k];
    if (a > mx) mx = a;
  }
  float vb = (float)R32(ADC1 + 0x8C) * V_PER_LSB;
  vbus_f += (vb - vbus_f) * 0.1f;
  uint32_t trip = (mx > I_TRIP_A ? F_OC : 0u) | (vb > V_OV + 1.0f ? F_OV : 0u);
  if (pwm_on && !(R32(TIM1 + 0x44) & 1u << 15)) trip |= F_DRV;     /* the break input (DRV_EN low) cleared MOE */
  if (pwm_on && trip) { pwm_gate(false); isr_trip |= trip; }       /* same-cycle trip */
  i_abs = mx > i_abs ? mx : i_abs;

  CLR(CS_ENC); delay_us(1);                          /* reply to the previous frame's request: one PWM period old */
  uint16_t rx = spi16(SPI1, as5047_read(AS5047_ANGLECOM));
  delay_us(1);
  SET(CS_ENC);
  static float mech;
  static uint16_t raw = 8192;
  if (as5047_angle_ok(rx, raw)) { raw = rx & 0x3FFF; mech = (float)raw * (TWO_PI / 16384.0f); if (bad) bad--; }
  else { enc_err++; if (bad < 40) bad += 2; }
  enc_ok = bad < 20;
  float d = mech - th_prev;
  if (d > TWO_PI / 2) d -= TWO_PI;
  if (d < -TWO_PI / 2) d += TWO_PI;
  th_prev = mech;
  speed_rad += (d * (float)F_PWM - speed_rad) * 0.05f;           /* 1000 rad/s corner */
  mech_rad = mech;

  float duty[3] = {0.5f, 0.5f, 0.5f};
  if (pwm_on) {
    float e = mech * POLE_PAIRS;
    if (aligning) foc_step(&foc, i[0], i[1], i[2], align_e, ALIGN_A, 0.0f, vbus_f, DT, duty);
    else foc_step(&foc, i[0], i[1], i[2], wrap_2pi(e - theta_offset + 1.5f * DT * speed_rad * POLE_PAIRS), 0.0f, iq_cmd, vbus_f, DT, duty);
  } else foc_reset(&foc);
  for (int k = 0; k < 3; k++) R32(TIM1 + 0x34 + 4 * k) = (uint32_t)(duty[k] * (float)ARR);
  iq_out = foc.iq_meas;
  id_out = foc.id_meas;
  isr_count++;
}

/* ---- ADS131M08: 10 words of 24 bits per frame ---- */
static void ads_frame(uint16_t c, uint16_t d, uint8_t *rx) {
  CLR(CS_ADC);
  for (int w = 0; w < 10; w++) {
    uint16_t v = w == 0 ? c : w == 1 ? d : 0;
    rx[3 * w] = spi8(SPI3, (uint8_t)(v >> 8)); rx[3 * w + 1] = spi8(SPI3, (uint8_t)v); rx[3 * w + 2] = spi8(SPI3, 0);
  }
  SET(CS_ADC);
}
static void ads_init(void) {
  uint8_t rx[30];
  CLR(ADC_nRESET); delay_us(500); SET(ADC_nRESET); delay_us(500);           /* reset needs 2048 CLKIN periods = 253 us */
  ads_frame(ads_wreg(3, 1), 0xFF0E, rx);             /* all channels, OSR 1024, high resolution: 3.95 kSPS */
  ads_frame(ads_wreg(4, 1), 0x5555, rx);             /* channels 0..3 gain 32: +-37.5 mV */
  ads_frame(ads_wreg(5, 1), 0x0055, rx);             /* 4, 5 gain 32; 6, 7 gain 1 (7 = excitation / 3) */
}

/* ---- joint encoder: BiSS-C on SPI2, MA idles high, SLO sampled on the rising edge ---- */
static void biss_read(void) {
  static uint8_t bad = 10;
  uint8_t b[BISS_BYTES];
  for (int tx = 0, rx = 0; rx < BISS_BYTES;) {       /* at most 3 bytes in flight: the control interrupt can delay us, the FIFO holds 4 */
    if (tx < BISS_BYTES && tx - rx < 3 && R32(SPI2 + 8) & 2u) { R8(SPI2 + 0x0C) = 0; tx++; }
    if (R32(SPI2 + 8) & 1u) b[rx++] = R8(SPI2 + 0x0C);
  }
  biss_t f;
  if (biss_parse(b, BISS_BYTES, JENC_BITS, &f) && !f.err) {
    joint_raw = JENC_DIR * (float)f.pos * (TWO_PI / (float)(1u << JENC_BITS));
    joint_pos = unwrap_rad(joint_raw - set.joint_zero, joint_ok ? joint_pos : 0.0f);
    if (bad) bad--;
  } else if (bad < 10) bad = (uint8_t)(bad + 2 > 10 ? 10 : bad + 2);
  joint_ok = bad < 6;
}

/* ---- settings in the last flash page: bank 2, page 127. The program runs from bank 1, so the control interrupt keeps running ---- */
#define SET_ADDR 0x0807F800u
static bool settings_load(void) {
  uint32_t *d = (uint32_t *)&set;
  for (unsigned i = 0; i < sizeof set / 4; i++) d[i] = R32(SET_ADDR + 4 * i);
  if (FLASH_OPTR & 1u << 22 && settings_ok(&set)) return true;
  settings_default(&set);
  return false;
}
static bool settings_save(void) {
  if (!(FLASH_OPTR & 1u << 22)) return false;        /* needs dual-bank mode (the factory setting) */
  set.crc = settings_crc(&set);
  const uint32_t *d = (const uint32_t *)&set;
  while (FLASH_SR & 1u << 16) {}
  if (FLASH_CR & 1u << 31) { FLASH_KEYR = 0x45670123u; FLASH_KEYR = 0xCDEF89ABu; }
  FLASH_SR = 0xC3FBu;                                /* clear old flags */
  FLASH_CR = 1u << 1 | 127u << 3 | 1u << 11;
  FLASH_CR |= 1u << 16;
  while (FLASH_SR & 1u << 16) {}
  FLASH_CR = 1u;
  for (unsigned i = 0; i < sizeof set / 4; i += 2) {
    R32(SET_ADDR + 4 * i) = d[i];
    __asm volatile("isb");
    R32(SET_ADDR + 4 * i + 4) = d[i + 1];
    while (FLASH_SR & 1u << 16) {}
  }
  FLASH_CR = 1u << 31;
  FLASH_ACR &= ~(1u << 10);                          /* drop stale data-cache lines before reading back */
  FLASH_ACR |= 1u << 12;
  FLASH_ACR &= ~(1u << 12);
  FLASH_ACR |= 1u << 10;
  for (unsigned i = 0; i < sizeof set / 4; i++) if (R32(SET_ADDR + 4 * i) != d[i]) return false;
  return true;
}
static bool settings_apply(const set_t *s) {         /* only with the bridge off */
  if (pwm_on || safe.st == ST_ALIGN || safe.st == ST_RUN) return false;
  switch (s->op) {
    case OP_FT_TARE:
      if (!ft_ok) return false;
      for (int k = 0; k < 6; k++) ft_sum[k] = 0;
      ft_tare_n = 256;                               /* the zero is ready 65 ms later; send "save" after that */
      return true;
    case OP_FT_MATRIX: if (s->index >= 36) return false; set.ft_m[s->index] = s->value; return true;
    case OP_JOINT_ZERO: if (!joint_ok) return false; set.joint_zero = joint_raw; joint_pos = 0; return true;
    case OP_SAVE: return ft_tare_n == 0 && settings_save();
    case OP_FORGET_ALIGN: set.aligned = 0; safe.aligned = false; return true;
    case OP_PARAM: {
      if (!motion_param_ok(s->index, s->value)) return false;
      float old = set.motion[s->index];
      set.motion[s->index] = s->value;
      if (!motion_params_ok(set.motion)) { set.motion[s->index] = old; return false; }
      motion.p[s->index] = s->value;
      return true;
    }
  }
  return false;
}
static void ft_update(void) {
  ft_ok = ft_ratio(ft, ft_r);
  if (!ft_tare_n) return;
  if (!ft_ok) { ft_tare_n = 0; set_result = 2; return; }
  for (int k = 0; k < 6; k++) ft_sum[k] += ft_r[k];
  if (--ft_tare_n == 0) for (int k = 0; k < 6; k++) set.ft_zero[k] = ft_sum[k] / 256.0f;
}

/* ---- FDCAN1: 1 Mbit/s, data 5 Mbit/s, from 85 MHz ---- */
#define CANR(o) R32(FDCAN1 + (o))
static void can_init(void) {
  CANR(0x18) |= 1; while (!(CANR(0x18) & 1)) {}
  CANR(0x18) |= 2;
  CANR(0x18) |= 1u << 8 | 1u << 9;
  CANR(0x1C) = 16u << 25 | 0u << 16 | 66u << 8 | 16u;       /* 85 tq: 1 + 67 + 17, sample 80 % */
  CANR(0x0C) = 1u << 23 | 0u << 16 | 11u << 8 | 3u << 4 | 3u;     /* 17 tq: 1 + 12 + 4, delay compensation */
  CANR(0x48) = 13u << 8;
  for (uint32_t a = SRAMCAN1; a < SRAMCAN1 + 0x350; a += 4) R32(a) = 0;
  R32(SRAMCAN1) = 2u << 30 | 1u << 27 | (0x100u + NODE_ID) << 16 | 0x7FFu;       /* classic filters to FIFO 0: commands, settings */
  R32(SRAMCAN1 + 4) = 2u << 30 | 1u << 27 | (0x200u + NODE_ID) << 16 | 0x7FFu;
  CANR(0x80) = 2u << 16 | 2u << 4 | 2u << 2 | 3u;            /* two standard filters, reject the rest and remote frames */
  CANR(0x18) &= ~1u;
}
static void can_poll(void) {
  if (CANR(0x18) & 1u) CANR(0x18) &= ~1u;            /* bus-off sets INIT: clear it, the controller rejoins after 129 x 11 recessive bits */
  while (CANR(0x90) & 15u) {
    uint32_t gi = CANR(0x90) >> 8 & 3u, a = SRAMCAN1 + 0xB0 + 72 * gi, w[4];
    for (int k = 0; k < 4; k++) w[k] = R32(a + 8 + 4 * k);
    uint32_t id = R32(a) >> 18 & 0x7FFu, len = dlc_bytes(R32(a + 4) >> 16 & 15u);
    cmd_t c;
    set_t st;
    if (id == 0x100u + NODE_ID) { if (cmd_decode((const uint8_t *)w, len, &c)) { cmd = c; cmd_ms = ms; } }
    else if (set_decode((const uint8_t *)w, len, &st)) { set_count++; set_result = settings_apply(&st) ? 1 : 2; }
    CANR(0x94) = gi;
  }
}
static void can_status(float temp) {
  if (CANR(0xC4) & 1u << 21) return;
  uint32_t pi = CANR(0xC4) >> 16 & 3u, a = SRAMCAN1 + 0x278 + 72 * pi, w[8];
  uint8_t *b = (uint8_t *)w;
  b[0] = (uint8_t)safe.st; b[1] = cmd.seq; put16(b + 2, (int32_t)safe.faults);
  put16(b + 4, (int32_t)(iq_out * 100)); put16(b + 6, (int32_t)(vbus_f * 100)); put16(b + 8, (int32_t)(temp * 10));
  put16(b + 10, (int32_t)(speed_rad * 10)); put_count16(b + 12, ft_count);
  for (int k = 0; k < 6; k++) { uint32_t v = (uint32_t)ft[k]; b[14 + 3 * k] = (uint8_t)v; b[15 + 3 * k] = (uint8_t)(v >> 8); b[16 + 3 * k] = (uint8_t)(v >> 16); }
  R32(a) = (0x180u + NODE_ID) << 18;
  R32(a + 4) = 13u << 16 | 1u << 20 | 1u << 21;              /* 32 bytes, bit-rate switch, FD */
  for (int k = 0; k < 8; k++) R32(a + 8 + 4 * k) = w[k];
  CANR(0xCC) = 1u << pi;
}

static void can_status2(void) {                      /* joint, speed, wrench: 48 bytes */
  if (CANR(0xC4) & 1u << 21) return;
  uint32_t pi = CANR(0xC4) >> 16 & 3u, a = SRAMCAN1 + 0x278 + 72 * pi, w[12] = {0};
  uint8_t *b = (uint8_t *)w;
  float f[6];
  ft_wrench(&set, ft_r, f);
  b[0] = (uint8_t)((joint_ok ? 1 : 0) | (ft_ok ? 2 : 0) | (safe.aligned ? 4 : 0) | (ft_tare_n ? 8 : 0) | (enc_ok ? 16 : 0));
  b[1] = set_count; b[2] = set_result; b[3] = (uint8_t)motion.mode;
  put_f(b + 4, joint_pos); put_f(b + 8, speed_rad); put_f(b + 12, motion.pos_ref);
  for (int k = 0; k < 6; k++) put_f(b + 16 + 4 * k, f[k]);
  R32(a) = (0x280u + NODE_ID) << 18;
  R32(a + 4) = 14u << 16 | 1u << 20 | 1u << 21;
  for (int k = 0; k < 12; k++) R32(a + 8 + 4 * k) = w[k];
  CANR(0xCC) = 1u << pi;
}

/* 10 k NTC (B = 3380) with 10 k to 3.3 V: piecewise linear, about 2 C error from 0 to 110 C */
static float ntc_c(uint32_t raw) {
  static const float R[] = {27.2f, 17.9f, 12.1f, 10.0f, 8.31f, 5.83f, 4.16f, 3.01f, 2.23f, 1.67f, 1.27f, 0.98f, 0.76f};
  static const float T[] = {0, 10, 20, 25, 30, 40, 50, 60, 70, 80, 90, 100, 110};
  if (raw > 4000) return -50.0f;                     /* open */
  float r = 10.0f * (float)raw / (4096.0f - (float)raw);
  if (r >= R[0]) return 0.0f;
  for (int k = 1; k < 13; k++) if (r >= R[k]) return T[k - 1] + (T[k] - T[k - 1]) * (R[k - 1] - r) / (R[k - 1] - R[k]);
  return 120.0f;                                     /* hotter than the table, or shorted: trips */
}

void systick_isr(void) { ms++; }

int main(void) {
  SCB_CPACR |= 0xFu << 20;
  __asm volatile("dsb\n isb");
  clock_init();
  SET(CS_DRV); SET(CS_ENC); SET(CS_ADC); CLR(BRAKE_EN); CLR(WD_EN); CLR(WDI); CLR(LED_STAT); CLR(ADC_nRESET);
#define X(net, port, pin, mode, af) gpio_cfg(PORT_##port, pin, #mode[0], af);
  PIN_MAP(X)
#undef X
  SYST_RVR = F_CPU / 1000 - 1; SYST_CVR = 0; SYST_CSR = 7;
  foc_init(&foc, MOTOR_R, MOTOR_L, CURRENT_BW, I_PEAK_A);
  safety_init(&safe);
  motion_init(&motion);
  if (settings_load() && set.aligned) { theta_offset = set.theta_offset; safe.aligned = true; }
  for (int k = 0; k < P_COUNT; k++) motion.p[k] = set.motion[k];
  spi_init(SPI1, 4);                                 /* 5.3 MHz: AS5047P allows 10, DRV8353 10 */
  spi_init(SPI3, 3);                                 /* 10.6 MHz */
  spi_init(SPI2, 5);                                 /* 2.66 MHz */
  R32(SPI2 + 0) &= ~(1u << 6);
  R32(SPI2 + 0) |= 2u;                               /* CPOL 1: mode 3 */
  R32(SPI2 + 0) |= 1u << 6;
  tim_init();
  adc_init();
  ads_init();
  can_init();
  SET(WD_EN);                                        /* external watchdog armed, 200 ms */

  uint32_t last = ms, isr_last = 0, ok_ms = 0;
  bool drv_ok = false, zeroed = false;
  for (;;) {
    can_poll();
    if (!GET(ADC_DRDY)) {
      uint8_t rx[30];
      ads_frame(0, 0, rx);
      for (int k = 0; k < 8; k++) ft[k] = ads_word(rx + 3 + 3 * k);
      ft_count++;
      ft_update();
    }
    if (ms == last) continue;
    last++;
    static float temp = 25.0f;
    if (R32(ADC2) & 4u) temp += (ntc_c(R32(ADC2 + 0x40)) - temp) * 0.1f;
    R32(ADC2 + 8) |= 4u;

    /* DRV8353 loses its registers when STO drops DRV_EN: set it up again, with the encoder interrupt held off */
    bool en = GET(DRV_EN);
    if (!en) { drv_ok = zeroed = false; ok_ms = 0; }
    else if (drv_ok && safe.st == ST_FAULT && !GET(nFAULT) && cmd.clear && !cmd.enable) { drv_ok = false; ok_ms = 0; }     /* clear its latch below */
    else if (!drv_ok && ++ok_ms > 5) {
      R32(ADC1 + 0x04) = 0;
      drv_ok = drv_setup();
      R32(ADC1) = 1u << 6;
      R32(ADC1 + 0x04) = 1u << 6;
      if (!drv_ok) ok_ms = 0;
    } else if (drv_ok && !zeroed && !pwm_on) {       /* current-sense offsets, bridge off */
      static int n; static float s[3];
      if (n == 0) s[0] = s[1] = s[2] = 0;
      for (int k = 0; k < 3; k++) s[k] += (float)R32(ADC1 + 0x80 + 4 * k);
      if (++n == 256) {
        bool sane = true;
        for (int k = 0; k < 3; k++) { i_off[k] = s[k] / 256.0f; sane &= i_off[k] > 1900 && i_off[k] < 2200; }
        n = 0;
        zeroed = sane;
      }
    }

    biss_read();
    /* alignment: compare the rotor before and after the sweep; it must have moved a quarter electrical turn forward */
    static float align_start;
    bool align_ok = false;
    if (safe.st == ST_ALIGN) {
      if (safe.t_state_ms == 298) align_start = mech_rad;
      float turn = wrap_2pi((mech_rad - align_start) * POLE_PAIRS + TWO_PI / 2) - TWO_PI / 2;
      align_ok = turn > 1.17f && turn < 1.97f;
      if (align_ok) theta_offset = wrap_2pi(mech_rad * POLE_PAIRS);
    }
    uint32_t mtrip = 0;
    float iq = 0;
    if (safe.st == ST_RUN) {
      motion_in_t mi = {.mode = (motion_mode_t)cmd.mode, .target = cmd.target, .iq_ff = cmd.iq_ff, .pos_ok = joint_ok, .pos = joint_pos,
                        .motor_speed = speed_rad, .iq_limit = safety_limit_iq(&safe, I_PEAK_A, 0.0f, vbus_f, temp)};
      iq = motion_step_1ms(&motion, &mi, &mtrip);
    } else motion_stop(&motion);

    __asm volatile("cpsid i");
    float ia = i_abs;
    i_abs = 0;
    uint32_t it = isr_trip;
    __asm volatile("cpsie i");
    inputs_t in = {.sto_a = GET(STO_A_OK), .sto_b = GET(STO_B_OK), .nfault = GET(nFAULT), .pgood = GET(PGOOD), .enc_ok = enc_ok,
                   .sensors_ok = drv_ok && zeroed, .cmd_enable = cmd.enable, .cmd_clear = cmd.clear,
                   .cmd_age_ms = cmd_ms ? ms - cmd_ms : 1000000u, .vbus = vbus_f, .temp_c = temp, .i_abs_max = ia, .isr_trips = it, .motion_trips = mtrip, .align_ok = align_ok};
    outputs_t o = safety_step_1ms(&safe, &in);
    if (safe.st == ST_RUN && !set.aligned) { set.aligned = 1; set.theta_offset = theta_offset; }     /* kept in flash only after "save" */
    align_e = align_angle(safe.t_state_ms);
    aligning = safe.st == ST_ALIGN;
    iq_cmd = safe.st == ST_RUN ? safety_limit_iq(&safe, iq, speed_rad, vbus_f, temp) : 0.0f;
    __asm volatile("cpsid i");
    if (safe.st == ST_FAULT) isr_trip &= ~safe.faults;
    if (safe.st == ST_IDLE) isr_trip = 0;            /* tripped in the same millisecond as a normal stop */
    if (!o.pwm_on) { if (pwm_on) pwm_gate(false); }
    else if (!pwm_on && !isr_trip) pwm_gate(true);
    __asm volatile("cpsie i");
    if (o.brake_release) SET(BRAKE_EN); else CLR(BRAKE_EN);

    if (last & 1) can_status(temp);                  /* every 2 ms and 4 ms: about 8 % of the bus per node */
    else if (last & 2) can_status2();
    if (safe.st == ST_FAULT ? (ms & 128) : safe.st == ST_RUN ? 1 : (ms & 512)) SET(LED_STAT); else CLR(LED_STAT);
    if ((last & 15) == 0 && isr_count != isr_last) {        /* kick only while the control interrupt is alive */
      isr_last = isr_count;
      if (last & 16) SET(WDI); else CLR(WDI);
    }
  }
}
