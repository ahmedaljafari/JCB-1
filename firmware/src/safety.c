#include "safety.h"

void safety_init(safety_t *s) { *s = (safety_t){.st = ST_INIT, .need_disable = true}; }

static uint32_t trips(const safety_t *s, const inputs_t *in) {
  uint32_t f = in->isr_trips;
  if (s->st == ST_RUN) f |= in->motion_trips;
  if (!in->sto_a || !in->sto_b) f |= F_STO;
  if (!in->pgood) f |= F_PGOOD;
  if (in->vbus > V_OV) f |= F_OV;
  if (in->vbus < V_UV) f |= F_UV;
  if (in->temp_c > T_TRIP_C || in->temp_c < -45.0f) f |= F_OT;          /* below -45 C: NTC open */
  if (!in->enc_ok) f |= F_ENC;
  if (s->st == ST_ALIGN || s->st == ST_RUN) {
    if (!in->nfault || !in->sensors_ok) f |= F_DRV;  /* nFAULT is also low while DRV_EN is low, so only when enabled */
    if (in->i_abs_max > I_TRIP_A) f |= F_OC;
    if (in->cmd_age_ms > CMD_TIMEOUT_MS) f |= F_CMD_TIMEOUT;
  }
  return f;
}

static void go(safety_t *s, state_t st) { s->st = st; s->t_state_ms = 0; }

outputs_t safety_step_1ms(safety_t *s, const inputs_t *in) {
  uint32_t f = trips(s, in);
  s->t_state_ms++;
  /* I2t: 2 s at 30 A from cold uses the whole budget; it empties at the same rate when at zero current */
  const float full = (I_PEAK_A * I_PEAK_A - I_CONT_A * I_CONT_A) * 2000.0f;
  s->i2t += (in->i_abs_max * in->i_abs_max - I_CONT_A * I_CONT_A) / full;
  if (s->i2t < 0.0f) s->i2t = 0.0f;
  if (s->i2t > 1.0f) s->i2t = 1.0f;
  /* after a fault or reset the master must first send "off": a real, fresh frame, not the absence of one */
  if (!in->cmd_enable && in->cmd_age_ms <= CMD_TIMEOUT_MS) s->need_disable = false;

  switch (s->st) {
    case ST_INIT:
      if (in->sensors_ok) go(s, ST_IDLE);
      break;
    case ST_IDLE:
      if (f == 0 && in->sensors_ok && in->cmd_enable && !s->need_disable && in->cmd_age_ms <= CMD_TIMEOUT_MS) go(s, s->aligned ? ST_RUN : ST_ALIGN);
      break;
    case ST_ALIGN:
    case ST_RUN:
      if (f) { s->faults |= f; s->need_disable = true; go(s, ST_FAULT); }
      else if (!in->cmd_enable) go(s, ST_IDLE);
      else if (s->st == ST_ALIGN && s->t_state_ms >= ALIGN_MS && !in->align_ok) { s->faults |= F_ALIGN; s->need_disable = true; go(s, ST_FAULT); }
      else if (s->st == ST_ALIGN && s->t_state_ms >= ALIGN_MS) { s->aligned = true; s->st = ST_RUN; }     /* timer keeps running: the brake stays open */
      break;
    case ST_FAULT:
      if (in->cmd_clear && !in->cmd_enable && in->cmd_age_ms <= CMD_TIMEOUT_MS && f == 0) { s->faults = 0; go(s, ST_IDLE); }
      break;
  }
  bool on = s->st == ST_ALIGN || s->st == ST_RUN;
  return (outputs_t){.pwm_on = on, .brake_release = on && s->t_state_ms > 20};      /* torque first, then the brake */
}

float align_angle(uint32_t t) {
  const float q = 1.57079633f;
  return t < 300 ? -q : t < 600 ? -q + q * (float)(t - 300) / 300.0f : 0.0f;
}

float safety_limit_iq(const safety_t *s, float iq, float speed, float vbus, float t) {
  float lim = I_PEAK_A - (I_PEAK_A - I_CONT_A) * (s->i2t > 0.9f ? (s->i2t - 0.9f) * 10.0f : 0.0f);
  if (t > T_DERATE_C) { float k = (T_TRIP_C - t) / (T_TRIP_C - T_DERATE_C); lim *= k > 0.0f ? k : 0.0f; }
  if (iq * speed < 0.0f && vbus > V_REGEN_A) {                                     /* generating: the supply cannot absorb it */
    float k = (V_REGEN_B - vbus) / (V_REGEN_B - V_REGEN_A);
    lim *= k > 0.0f ? k : 0.0f;
  }
  return iq > lim ? lim : (iq < -lim ? -lim : iq);
}
