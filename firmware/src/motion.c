#include "motion.h"
#include "safety.h"
#define DT 1e-3f
/* EXAMPLE values for the simulated motor (6e-5 kg m2, 0.084 Nm/A, 50:1). Tune them for the real joint. */
const float motion_default[P_COUNT] = {50.0f, 15.0f, 0.13f, 5.0f, 2.0f, 10.0f, -2.5f, 2.5f, 0.15f};
static const float LO[P_COUNT] = {1.0f, 0.0f, 0.0f, 0.0f, 0.01f, 0.1f, -3.1f, -3.1f, 0.005f};
static const float HI[P_COUNT] = {500.0f, 200.0f, 10.0f, 500.0f, 50.0f, 1000.0f, 3.1f, 3.1f, 1.0f};

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float absf(float x) { return x < 0 ? -x : x; }
static float sqrt_f(float x) {
#if defined(__ARM_FP) && !defined(__aarch64__)     /* 64-bit ARM PCs define __ARM_FP too */
  float r; __asm volatile("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x)); return r;
#else
  return __builtin_sqrtf(x);
#endif
}
bool motion_param_ok(int i, float v) { return i >= 0 && i < P_COUNT && v >= LO[i] && v <= HI[i]; }     /* false for NaN too */
bool motion_params_ok(const float p[P_COUNT]) {
  for (int i = 0; i < P_COUNT; i++) if (!motion_param_ok(i, p[i])) return false;
  return p[P_POS_MIN] < p[P_POS_MAX];
}
void motion_stop(motion_t *m) { m->active = false; m->integ = 0; m->v_ref = 0; }
void motion_init(motion_t *m) {
  for (int i = 0; i < P_COUNT; i++) m->p[i] = motion_default[i];
  m->mode = MODE_TORQUE; m->pos_ref = 0;
  motion_stop(m);
}

float motion_step_1ms(motion_t *m, const motion_in_t *in, uint32_t *trips) {
  const float *p = m->p;
  float v = in->motor_speed / p[P_GEAR];
  if (!m->active || m->mode != in->mode) {                    /* take over from where the joint is now */
    if (!m->active) m->integ = 0;
    m->active = true; m->mode = in->mode; m->pos_ref = in->pos; m->v_ref = v;
  }
  if (absf(v) > 1.5f * p[P_V_MAX]) *trips |= F_SPEED;
  if (in->mode != MODE_TORQUE && !in->pos_ok) *trips |= F_JENC;
  if (in->pos_ok && (in->pos < p[P_POS_MIN] - 0.1f || in->pos > p[P_POS_MAX] + 0.1f)) {
    /* past the soft limits: a command back into the range is allowed, one further out is not */
    float out = in->pos > p[P_POS_MAX] ? in->target : -in->target;
    if (in->mode != MODE_POSITION && out > 0) *trips |= F_LIMIT;
  }
  if (in->mode == MODE_TORQUE) { m->integ = 0; return clampf(in->target, -in->iq_limit, in->iq_limit); }

  float vt, dv = p[P_A_MAX] * DT;
  if (in->mode == MODE_POSITION) {
    float e = clampf(in->target, p[P_POS_MIN], p[P_POS_MAX]) - m->pos_ref;
    float b = sqrt_f(2.0f * 0.8f * p[P_A_MAX] * absf(e));     /* speed from which it can still stop at the target */
    vt = clampf(b, 0, p[P_V_MAX]);
    vt = clampf(vt, 0, absf(e) / DT);
    if (e < 0) vt = -vt;
  } else {
    vt = clampf(in->target, -p[P_V_MAX], p[P_V_MAX]);
    float room = (vt > 0 ? p[P_POS_MAX] - in->pos : in->pos - p[P_POS_MIN]);
    float b = sqrt_f(2.0f * 0.8f * p[P_A_MAX] * (room > 0 ? room : 0));     /* slow down before the soft limits */
    vt = clampf(vt, -b, b);
  }
  m->v_ref += clampf(vt - m->v_ref, -dv, dv);
  float v_cmd = m->v_ref;
  if (in->mode == MODE_POSITION) {
    m->pos_ref += m->v_ref * DT;
    float err = m->pos_ref - in->pos;
    if (absf(err) > p[P_FOLLOW]) *trips |= F_FOLLOW;
    v_cmd += p[P_KP_POS] * err;
  }
  float e = v_cmd * p[P_GEAR] - in->motor_speed;
  float u = p[P_KP_V] * e + m->integ + in->iq_ff, s = clampf(u, -in->iq_limit, in->iq_limit);
  if (u == s || (u > s && e < 0) || (u < s && e > 0)) m->integ = clampf(m->integ + p[P_KI_V] * e * DT, -in->iq_limit, in->iq_limit);
  return s;
}
