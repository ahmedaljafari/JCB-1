/* PC tests of the pure modules: FOC maths against a simulated PMSM, state machine, limits, frame encoding. */
#include <math.h>
#include <stdio.h>
#include "../src/foc.h"
#include "../src/proto.h"
#include "../src/safety.h"
#include "../src/motion.h"
#include "../src/sensors.h"
static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* dq motor model, 0.20 ohm, 150 uH, 7 pole pairs, 20 steps per PWM period; duties apply one period late as on the MCU */
typedef struct { double id, iq, w, th; } mot_t;
static void motor(mot_t *m, const float d[3], double vbus, double dt, double load) {
  const double R = 0.2, L = 150e-6, lam = 0.008, J = 6e-5, pp = 7;
  double va = d[0] * vbus, vb = d[1] * vbus, vc = d[2] * vbus, n = (va + vb + vc) / 3, al = va - n, be = (vb - vc) / sqrt(3);
  for (int k = 0; k < 20; k++) {
    double e = m->th * pp, h = dt / 20, vd = al * cos(e) + be * sin(e), vq = -al * sin(e) + be * cos(e), we = m->w * pp;
    double did = (vd - R * m->id + we * L * m->iq) / L, diq = (vq - R * m->iq - we * L * m->id - we * lam) / L;
    m->id += did * h; m->iq += diq * h;
    if (load >= 0) { m->w += (1.5 * pp * lam * m->iq - load * m->w) / J * h; }          /* load < 0: rotor locked */
    m->th += m->w * h;
  }
}
static void phase(const mot_t *m, float i[3]) {
  for (int k = 0; k < 3; k++) { double e = m->th * 7 - k * 2 * M_PI / 3; i[k] = (float)(m->id * cos(e) - m->iq * sin(e)); }
}

static void biss_make(uint8_t *b, int idle, int ack, uint32_t pos, int bits, int ne, int nw, int flip) {
  uint64_t v = 0; int n = 0;
  char s[96]; for (int i = 0; i < idle; i++) s[n++] = 1; for (int i = 0; i < ack; i++) s[n++] = 0; s[n++] = 1; s[n++] = 0;
  for (int i = bits - 1; i >= 0; i--) s[n++] = pos >> i & 1;
  s[n++] = (char)ne; s[n++] = (char)nw;
  /* CRC by polynomial long division, written independently of the firmware: message * 2^6 mod x^6 + x + 1, inverted */
  v = ((uint64_t)pos << 2 | (uint64_t)(ne << 1 | nw)) << 6;
  for (int i = bits + 7; i >= 6; i--) if (v >> i & 1) v ^= (uint64_t)0x43 << (i - 6);
  v = ~v & 63; for (int i = 5; i >= 0; i--) s[n++] = (char)(v >> i & 1);
  while (n < BISS_BYTES * 8) s[n++] = 0;
  if (flip >= 0) s[idle + ack + 2 + flip] ^= 1;
  for (int i = 0; i < BISS_BYTES; i++) { b[i] = 0; for (int k = 0; k < 8; k++) b[i] = (uint8_t)(b[i] << 1 | s[8 * i + k]); }
}
static void test_sensors(void) {
  uint8_t b[BISS_BYTES]; biss_t r; uint32_t x = 12345;
  for (int n = 0; n < 2000; n++) {
    x = x * 1103515245u + 12345u; uint32_t pos = x >> 8 & 0x7FFFF; int idle = 1 + n % 5, ack = 1 + n % 23;
    biss_make(b, idle, ack, pos, 19, 1, 1, -1); CHECK(biss_parse(b, BISS_BYTES, 19, &r) && r.pos == pos && !r.err && !r.warn, "biss %u", pos);
    biss_make(b, idle, ack, pos, 19, 1, 1, n % 27); CHECK(!biss_parse(b, BISS_BYTES, 19, &r), "biss bit error passed");
  }
  biss_make(b, 2, 3, 77, 19, 0, 1, -1); CHECK(biss_parse(b, BISS_BYTES, 19, &r) && r.err && !r.warn, "biss error flag");
  for (int k = 0; k < BISS_BYTES; k++) b[k] = 0xFF;
  CHECK(!biss_parse(b, BISS_BYTES, 19, &r), "no encoder");
  for (int k = 0; k < BISS_BYTES; k++) b[k] = 0;
  CHECK(!biss_parse(b, BISS_BYTES, 19, &r), "stuck low");
  CHECK(fabs(unwrap_rad(0.1f, 6.2f) - 6.3832f) < 1e-3 && fabs(unwrap_rad(6.2f, 0.1f) + 0.0832f) < 1e-3, "unwrap");
  settings_t s; settings_default(&s); s.crc = settings_crc(&s); CHECK(settings_ok(&s), "settings");
  ((uint8_t *)&s)[100] ^= 4; CHECK(!settings_ok(&s), "corrupt settings accepted"); ((uint8_t *)&s)[100] ^= 4;
  s.motion[P_GEAR] = NAN; s.crc = settings_crc(&s); CHECK(!settings_ok(&s), "NaN gain accepted");
  for (unsigned k = 0; k < sizeof s; k++) ((uint8_t *)&s)[k] = 0xFF;
  CHECK(!settings_ok(&s), "blank flash accepted");
  settings_default(&s); int32_t raw[8] = {0}; float q[6], w[6];
  raw[7] = (int32_t)(2.5 / 3 / 1.2 * 8388608); raw[2] = (int32_t)(0.005 * 32 / 1.2 * 8388608);       /* 5 mV on a 2.5 V bridge = 2 mV/V */
  CHECK(ft_ratio(raw, q) && fabs(q[2] - 0.002) < 1e-6 && q[0] == 0, "ratio %g", q[2]);
  s.ft_zero[2] = 0.001f; s.ft_m[1 * 6 + 2] = 5000; ft_wrench(&s, q, w); CHECK(fabs(w[1] - 5) < 0.01 && fabs(w[2] - 0.001) < 1e-6, "wrench %f", w[1]);
  raw[7] = 0; CHECK(!ft_ratio(raw, q), "no excitation"); raw[7] = 5800000; raw[0] = 8388607; CHECK(!ft_ratio(raw, q), "overload");
}
/* rotor in the alignment field, from every start angle, light and heavy friction, 5 A */
static void test_align(void) {
  double worst = 0;
  for (int k = 0; k < 72; k++) for (int fr = 0; fr < 2; fr++) {
    double e0 = k * 5 * M_PI / 180, th = e0 / 7, w = 0, start = 0;
    for (int t = 0; t < ALIGN_MS; t++) {
      if (t == 298) start = th;
      for (int n = 0; n < 100; n++) { double tq = 1.5 * 7 * 0.008 * 5 * sin(align_angle((uint32_t)t) - th * 7) - (fr ? 3e-3 : 8e-4) * w; w += tq / 6e-5 * 1e-5; th += w * 1e-5; }
    }
    double turn = remainder((th - start) * 7, 2 * M_PI), err = remainder(th * 7, 2 * M_PI);
    worst = fmax(worst, fabs(err)); CHECK(fabs(turn - M_PI / 2) < 0.4 && fabs(err) < 0.1, "align from %d deg: turn %.2f error %.2f", k * 5, turn, err);
  }
  printf("alignment from 72 start angles: worst error %.1f deg electrical\n", worst * 180 / M_PI);
}
/* motor + 50:1 gearbox + joint with a gravity load, FOC at 20 kHz, motion loop at 1 kHz, encoders quantised as on the board */
typedef struct { mot_t m; foc_t f; float d[3], spd, prev, iq; motion_t mo; uint32_t trips; double grav; int locked; } joint_t;
static double jpos(const joint_t *j) { return j->m.th / 50; }
static void joint_init(joint_t *j) { *j = (joint_t){.d = {.5f, .5f, .5f}}; foc_init(&j->f, 0.2f, 150e-6f, 6283.0f, I_PEAK_A); motion_init(&j->mo); }
static void joint_ms(joint_t *j, motion_mode_t mode, float target, int pos_ok) {
  motion_in_t in = {mode, target, 0, pos_ok, (float)(floor(jpos(j) / (2 * M_PI) * 524288) * 2 * M_PI / 524288), j->spd, 20};
  j->iq = motion_step_1ms(&j->mo, &in, &j->trips);
  for (int n = 0; n < 20; n++) {
    float i[3], nd[3]; phase(&j->m, i);
    float mech = (float)(floor(fmod(j->m.th + 1000 * M_PI, 2 * M_PI) / (2 * M_PI) * 16384) * 2 * M_PI / 16384), dd = mech - j->prev;
    if (dd > M_PI) dd -= (float)(2 * M_PI);
    if (dd < -M_PI) dd += (float)(2 * M_PI);
    j->prev = mech; j->spd += (dd * 20000 - j->spd) * 0.05f;
    foc_step(&j->f, i[0], i[1], i[2], wrap_2pi((float)fmod(mech * 7 + 1.5 * 5e-5 * j->spd * 7, 2 * M_PI)), 0, j->iq, 48, 5e-5f, nd);
    double w0 = j->m.w; motor(&j->m, j->d, 48, 5e-5, 2e-4);
    j->m.w -= j->grav * cos(jpos(j)) / 50 / 6e-5 * 5e-5;
    if (j->locked) { j->m.w = 0; (void)w0; }
    for (int k = 0; k < 3; k++) j->d[k] = nd[k];
  }
}
static void test_joint(void) {
  joint_t j; double pk = -9, vmax = 0;
  joint_init(&j); j.grav = 15;                                          /* 15 Nm at the joint = 0.3 Nm at the motor */
  for (int n = 0; n < 300; n++) joint_ms(&j, MODE_POSITION, 0, 1);
  CHECK(fabs(jpos(&j)) < 0.01 && !j.trips, "hold under load: %f trips %u", jpos(&j), j.trips);
  for (int n = 0; n < 2500; n++) { joint_ms(&j, MODE_POSITION, 1.0f, 1); pk = fmax(pk, jpos(&j)); vmax = fmax(vmax, fabs(j.m.w / 50)); }
  printf("position move 0 -> 1 rad: final %.4f, peak %.4f rad, top speed %.2f rad/s\n", jpos(&j), pk, vmax);
  CHECK(fabs(jpos(&j) - 1) < 0.002 && pk < 1.01 && vmax < 2.2 && !j.trips, "move: %f peak %f v %f trips %u", jpos(&j), pk, vmax, j.trips);
  for (int n = 0; n < 4000; n++) joint_ms(&j, MODE_POSITION, 9.0f, 1);
  CHECK(fabs(jpos(&j) - 2.5) < 0.002 && !j.trips, "target must stop at the soft limit: %f", jpos(&j));
  joint_init(&j); j.grav = 15; for (int n = 0; n < 1000; n++) joint_ms(&j, MODE_SPEED, 1.0f, 1);
  printf("speed 1 rad/s: %.3f rad/s\n", j.m.w / 50); CHECK(fabs(j.m.w / 50 - 1) < 0.03 && !j.trips, "speed %f trips %u", j.m.w / 50, j.trips);
  for (int n = 0; n < 4000; n++) joint_ms(&j, MODE_SPEED, 1.0f, 1);
  CHECK(jpos(&j) < 2.55 && jpos(&j) > 2.4 && !j.trips, "speed mode must stop at the soft limit: %f trips %u", jpos(&j), j.trips);
  joint_init(&j); j.locked = 1; for (int n = 0; n < 500; n++) joint_ms(&j, MODE_POSITION, 1.0f, 1); CHECK(j.trips & F_FOLLOW, "jammed joint not detected");
  joint_init(&j); joint_ms(&j, MODE_POSITION, 0, 0); CHECK(j.trips & F_JENC, "lost joint encoder not detected");
  joint_init(&j); for (int n = 0; n < 1000 && !(j.trips & F_SPEED); n++) joint_ms(&j, MODE_TORQUE, 10, 1); CHECK(j.trips & F_SPEED && fabs(j.m.w / 50) < 3.6, "overspeed not detected, %f", j.m.w / 50);
  motion_t mo; uint32_t tr = 0; motion_init(&mo); motion_in_t in = {MODE_TORQUE, 5, 0, 1, 2.7f, 0, 20}; motion_step_1ms(&mo, &in, &tr); CHECK(tr == F_LIMIT, "limit");
  tr = 0; in.target = -5; CHECK(motion_step_1ms(&mo, &in, &tr) == -5 && !tr, "way back from the limit"); in.target = 50; in.pos = 0; CHECK(motion_step_1ms(&mo, &in, &tr) == 20, "iq limit");
}
int main(void) {
  double me = 0;
  for (double a = -20; a < 20; a += 0.001) { float s, c; fast_sincos((float)a, &s, &c); me = fmax(me, fmax(fabs(s - sin((float)a)), fabs(c - cos((float)a)))); }
  CHECK(me < 2e-5, "sincos error %g", me);

  foc_t f; foc_init(&f, 0.2f, 150e-6f, 6283.0f, I_PEAK_A);
  mot_t m = {0}; float d[3] = {.5f, .5f, .5f}, nd[3], i[3]; const double dt = 5e-5;
  double peak = 0, t90 = -1;
  for (int n = 0; n < 200; n++) {                                  /* 10 A step at standstill, rotor locked */
    phase(&m, i); foc_step(&f, i[0], i[1], i[2], (float)(m.th * 7), 0, 10, 48, (float)dt, nd);
    motor(&m, d, 48, dt, -1);
    for (int k = 0; k < 3; k++) { CHECK(nd[k] >= 0.0599f && nd[k] <= 0.9401f, "duty %f", nd[k]); d[k] = nd[k]; }
    peak = fmax(peak, m.iq); if (t90 < 0 && m.iq > 9) t90 = n * dt;
  }
  printf("current step 10 A: final %.2f A, peak %.2f A, 90 %% in %.0f us\n", m.iq, peak, t90 * 1e6);
  CHECK(fabs(m.iq - 10) < 0.2 && fabs(m.id) < 0.2, "steady state id %f iq %f", m.id, m.iq);
  CHECK(peak < 12.5, "overshoot %f", peak); CHECK(t90 > 0 && t90 < 1e-3, "slow %f", t90);

  double imax = 0;                                                  /* free run into voltage saturation, then reverse torque */
  for (int n = 0; n < 40000; n++) {
    float ref = n < 20000 ? 20.0f : -20.0f, ph[3];
    phase(&m, ph); foc_step(&f, ph[0], ph[1], ph[2], wrap_2pi((float)fmod(m.th * 7 + 1.5 * dt * m.w * 7, 2 * M_PI)), 0, ref, 48, (float)dt, nd);
    motor(&m, d, 48, dt, 5e-5); for (int k = 0; k < 3; k++) d[k] = nd[k];
    imax = fmax(imax, hypot(m.id, m.iq));
    if (n == 19999) { printf("speed limit reached: %.0f rpm\n", m.w * 60 / (2 * M_PI)); CHECK(m.w > 300, "speed %f", m.w); }
  }
  printf("worst current through saturation and reversal: %.1f A\n", imax);
  CHECK(imax < I_TRIP_A, "current %f", imax); CHECK(m.w < 0, "did not reverse: %f", m.w);
  foc_step(&f, 0, 0, 0, 0, 0, 100, 48, (float)dt, nd); CHECK(!isnan(nd[0]), "nan");

  safety_t s; safety_init(&s);
  inputs_t ok = {.sto_a = 1, .sto_b = 1, .nfault = 1, .pgood = 1, .enc_ok = 1, .sensors_ok = 1, .align_ok = 1, .vbus = 48, .temp_c = 25}, in = ok;
  outputs_t o = safety_step_1ms(&s, &in); safety_step_1ms(&s, &in); CHECK(s.st == ST_IDLE && !o.pwm_on && !o.brake_release, "idle");
  in.cmd_enable = 1; o = safety_step_1ms(&s, &in); CHECK(s.st == ST_ALIGN && o.pwm_on && !o.brake_release, "align");
  for (int n = 0; n < ALIGN_MS + 1; n++) o = safety_step_1ms(&s, &in);
  CHECK(s.st == ST_RUN && o.pwm_on && o.brake_release, "run, brake must not close again");
  for (int n = 0; n < 30; n++) o = safety_step_1ms(&s, &in);
  CHECK(o.brake_release, "brake");
  safety_t run = s;
#define TRIP(field, val, bit) do { s = run; in = ok; in.cmd_enable = 1; in.field = val; o = safety_step_1ms(&s, &in); \
    CHECK(s.st == ST_FAULT && !o.pwm_on && !o.brake_release && (s.faults & bit), "trip " #field); } while (0)
  TRIP(sto_a, 0, F_STO); TRIP(sto_b, 0, F_STO); TRIP(nfault, 0, F_DRV); TRIP(i_abs_max, 34, F_OC); TRIP(vbus, 58, F_OV);
  TRIP(vbus, 15, F_UV); TRIP(temp_c, 101, F_OT); TRIP(temp_c, -50, F_OT); TRIP(cmd_age_ms, 51, F_CMD_TIMEOUT); TRIP(enc_ok, 0, F_ENC); TRIP(pgood, 0, F_PGOOD);
  in = ok; in.cmd_enable = 1; in.cmd_clear = 1; safety_step_1ms(&s, &in); CHECK(s.st == ST_FAULT, "must not clear while enabled");
  in.cmd_enable = 0; safety_step_1ms(&s, &in); CHECK(s.st == ST_IDLE, "clear");
  safety_init(&s); in = ok; in.cmd_enable = 1; safety_step_1ms(&s, &in); o = safety_step_1ms(&s, &in); CHECK(s.st == ST_IDLE && !o.pwm_on, "enable held at boot must not start");
  /* power-up as main() does it: no frame yet, sensors not ready, then a master that already holds "enable" */
  safety_init(&s); in = ok; in.sensors_ok = 0; in.cmd_age_ms = 1000000;
  for (int n = 0; n < 300; n++) o = safety_step_1ms(&s, &in);
  in = ok; in.cmd_enable = 1; for (int n = 0; n < 50; n++) { o = safety_step_1ms(&s, &in); CHECK(s.st == ST_IDLE && !o.pwm_on, "started without an off frame"); }
  in.cmd_enable = 0; safety_step_1ms(&s, &in); in.cmd_enable = 1; safety_step_1ms(&s, &in); CHECK(s.st == ST_ALIGN, "off then on must start");
  /* STO opens and closes again while the master holds enable + clear */
  s = run; in = ok; in.cmd_enable = 1; in.cmd_clear = 1; in.sto_a = 0; in.sensors_ok = 0; safety_step_1ms(&s, &in);
  in.sto_a = 1; for (int n = 0; n < 400; n++) { in.sensors_ok = n > 260; o = safety_step_1ms(&s, &in); CHECK(s.st == ST_FAULT && !o.pwm_on && !o.brake_release, "restart after STO"); }
  in.cmd_enable = 0; in.cmd_age_ms = 60; safety_step_1ms(&s, &in); CHECK(s.st == ST_FAULT, "stale frame must not clear");
  TRIP(sensors_ok, 0, F_DRV); TRIP(isr_trips, F_OV, F_OV); TRIP(isr_trips, F_OC, F_OC);
  TRIP(motion_trips, F_FOLLOW, F_FOLLOW);
  safety_init(&s); in = ok; safety_step_1ms(&s, &in); safety_step_1ms(&s, &in); in.cmd_enable = 1; in.align_ok = 0;
  for (int n = 0; n < ALIGN_MS + 5; n++) o = safety_step_1ms(&s, &in);
  CHECK(s.st == ST_FAULT && s.faults == F_ALIGN && !s.aligned && !o.pwm_on, "bad alignment must fault");
  s = run; in = ok; in.cmd_enable = 1; in.i_abs_max = 30; int n30 = 0; while (safety_limit_iq(&s, 30, 1, 48, 25) > 21.3f && n30 < 9999) { safety_step_1ms(&s, &in); n30++; }
  printf("30 A allowed for %.2f s\n", n30 / 1000.0); CHECK(n30 > 1700 && n30 < 2050, "i2t %d", n30);
  CHECK(safety_limit_iq(&run, -10, 100, 55, 25) == 0, "regen limit"); CHECK(safety_limit_iq(&run, 10, 100, 55, 25) == 10, "motoring stays");
  CHECK(fabs(safety_limit_iq(&run, 30, 1, 48, 90) - 15) < 0.01, "derate");

  CHECK(as5047_read(0x3FFF) == 0xFFFF, "as5047 %x", as5047_read(0x3FFF)); CHECK(!as5047_ok(0x0001) && as5047_ok(0x8001) && !as5047_ok(0x4000), "parity");
  CHECK(as5047_angle_ok(0, 3) && as5047_angle_ok(0, 16380) && !as5047_angle_ok(0, 8000), "angle zero");
  CHECK(drv_write(3, 0x333) == 0x1B33 && drv_read(3) == 0x9800, "drv"); CHECK(ads_wreg(3, 1) == 0x6180 && ads_rreg(0, 1) == 0xA000, "ads");
  CHECK(ads_word((uint8_t[]){0xFF, 0xFF, 0xFE}) == -2 && ads_word((uint8_t[]){0x7F, 0xFF, 0xFF}) == 8388607, "24 bit");
  uint8_t fr[16] = {1, 7, 2}; cmd_t c; put_f(fr + 4, -1.25f); put_f(fr + 8, 0.5f);
#define SEAL(f, n) do { uint8_t x = 0; for (int q = 0; q < n - 1; q++) x ^= f[q]; f[n - 1] = (uint8_t)~x; } while (0)
  SEAL(fr, 16); CHECK(cmd_decode(fr, 16, &c) && c.enable && !c.clear && c.seq == 7 && c.mode == 2 && c.target == -1.25f && c.iq_ff == 0.5f, "cmd");
  CHECK(!cmd_decode(fr, 12, &c), "length"); fr[5] ^= 1; CHECK(!cmd_decode(fr, 16, &c), "checksum");
  put_f(fr + 4, NAN); SEAL(fr, 16); CHECK(!cmd_decode(fr, 16, &c), "NaN"); put_f(fr + 4, 0); fr[2] = 3; SEAL(fr, 16); CHECK(!cmd_decode(fr, 16, &c), "mode");
  CHECK(dlc_bytes(8) == 8 && dlc_bytes(10) == 16 && dlc_bytes(13) == 32 && dlc_bytes(15) == 64, "dlc");
  uint8_t p2[2]; put_count16(p2, 32768); CHECK(p2[0] == 0 && p2[1] == 0x80, "counter must not saturate");
  put_count16(p2, 65537); CHECK(p2[0] == 1 && p2[1] == 0, "counter must wrap");
  put16(p2, 40000); CHECK(p2[0] == 0xFF && p2[1] == 0x7F, "measurements must saturate");
  test_sensors();
  test_align();
  test_joint();
  printf("%d checks, %d failed\n", checks, fails);
  return fails != 0;
}
