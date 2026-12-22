/* Field-oriented current control. Pure maths, no hardware access: also built and tested on the PC. */
#ifndef FOC_H
#define FOC_H
typedef struct { float kp, ki, integ, limit; } pi_t;
typedef struct {
  pi_t id, iq;
  float i_max;                 /* A, phase amplitude limit */
  float duty_max;              /* leaves the low-side window the shunts need */
  float id_meas, iq_meas, vd, vq;
} foc_t;
void foc_init(foc_t *f, float r_ohm, float l_h, float bw_rad_s, float i_max);
void foc_reset(foc_t *f);
/* ia, ib, ic: current out of the board (A). theta: electrical angle (rad). dt: s. duty: 0..1 per phase. */
void foc_step(foc_t *f, float ia, float ib, float ic, float theta, float id_ref, float iq_ref, float vbus, float dt, float duty[3]);
float wrap_2pi(float a);
void fast_sincos(float a, float *s, float *c);
#endif
