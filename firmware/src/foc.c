#include "foc.h"
#define TWO_PI 6.28318530718f
#define PI_F 3.14159265359f

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static float sqrt_f(float x) {
#if defined(__ARM_FP) && !defined(__aarch64__)     /* 64-bit ARM PCs define __ARM_FP too */
  float r; __asm volatile("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x)); return r;
#else
  return __builtin_sqrtf(x);
#endif
}

float wrap_2pi(float a) {
  while (a >= TWO_PI) a -= TWO_PI;
  while (a < 0.0f) a += TWO_PI;
  return a;
}

/* sin of x in [-pi, pi]: odd polynomial on [-pi/2, pi/2] after folding, error below 4e-6 */
static float sin_f(float x) {
  if (x > PI_F * 0.5f) x = PI_F - x;
  else if (x < -PI_F * 0.5f) x = -PI_F - x;
  float y = x * x;
  return x * (1.0f + y * (-1.6666667e-1f + y * (8.3333310e-3f + y * (-1.9840874e-4f + y * 2.7525562e-6f))));
}

void fast_sincos(float a, float *s, float *c) {
  a = wrap_2pi(a);
  if (a > PI_F) a -= TWO_PI;
  *s = sin_f(a);
  float b = a + PI_F * 0.5f;
  if (b > PI_F) b -= TWO_PI;
  *c = sin_f(b);
}

void foc_reset(foc_t *f) { f->id.integ = f->iq.integ = 0.0f; f->vd = f->vq = 0.0f; }

void foc_init(foc_t *f, float r, float l, float bw, float i_max) {
  f->id.kp = f->iq.kp = l * bw;            /* pole-zero cancellation: Kp = L w, Ki = R w */
  f->id.ki = f->iq.ki = r * bw;
  f->i_max = i_max;
  f->duty_max = 0.94f;
  foc_reset(f);
}

/* conditional integration: the integrator only moves when it does not push further into the limit */
static float pi_step(pi_t *p, float e, float dt) {
  float u = p->kp * e + p->integ;
  float s = clampf(u, -p->limit, p->limit);
  if (u == s || (u > s && e < 0.0f) || (u < s && e > 0.0f)) p->integ = clampf(p->integ + p->ki * e * dt, -p->limit, p->limit);
  return s;
}

void foc_step(foc_t *f, float ia, float ib, float ic, float theta, float id_ref, float iq_ref, float vbus, float dt, float duty[3]) {
  float s, c;
  fast_sincos(theta, &s, &c);
  float al = (2.0f * ia - ib - ic) * (1.0f / 3.0f);          /* amplitude-invariant Clarke, common mode removed */
  float be = (ib - ic) * 0.57735027f;
  f->id_meas = al * c + be * s;
  f->iq_meas = -al * s + be * c;

  id_ref = clampf(id_ref, -f->i_max, f->i_max);              /* total amplitude <= i_max, d axis first */
  float q = sqrt_f(clampf(f->i_max * f->i_max - id_ref * id_ref, 0.0f, 1e9f));
  iq_ref = clampf(iq_ref, -q, q);

  float vm = vbus * 0.57735027f * (2.0f * f->duty_max - 1.0f);   /* linear SVPWM range inside the duty limits */
  if (vm < 0.1f) vm = 0.1f;
  f->id.limit = vm;
  f->vd = pi_step(&f->id, id_ref - f->id_meas, dt);
  f->iq.limit = sqrt_f(clampf(vm * vm - f->vd * f->vd, 0.0f, 1e9f));
  f->vq = pi_step(&f->iq, iq_ref - f->iq_meas, dt);

  float va = f->vd * c - f->vq * s, vb = f->vd * s + f->vq * c;
  float v[3] = {va, -0.5f * va + 0.8660254f * vb, -0.5f * va - 0.8660254f * vb};
  float hi = v[0], lo = v[0];
  for (int i = 1; i < 3; i++) { if (v[i] > hi) hi = v[i]; if (v[i] < lo) lo = v[i]; }
  float cm = 0.5f * (hi + lo), k = vbus > 1.0f ? 1.0f / vbus : 0.0f;     /* min-max injection = SVPWM */
  for (int i = 0; i < 3; i++) duty[i] = clampf(0.5f + (v[i] - cm) * k, 1.0f - f->duty_max, f->duty_max);
}
