/* Drive state machine and trips. Pure logic, no hardware access: also built and tested on the PC. */
#ifndef SAFETY_H
#define SAFETY_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { ST_INIT, ST_IDLE, ST_ALIGN, ST_RUN, ST_FAULT } state_t;
enum { F_STO = 1, F_DRV = 2, F_OC = 4, F_OV = 8, F_UV = 16, F_OT = 32, F_CMD_TIMEOUT = 64, F_ENC = 128, F_PGOOD = 256,
       F_JENC = 512, F_FOLLOW = 1024, F_SPEED = 2048, F_LIMIT = 4096, F_ALIGN = 8192 };
#define I_PEAK_A 30.0f         /* phase amplitude: the board's 2 s peak */
#define I_CONT_A 21.2f         /* 15 A RMS */
#define I_TRIP_A 33.0f         /* CSA range is about +-35 A (gain 20, 2 mOhm, 3.3 V) */
#define V_REGEN_A 52.0f        /* braking torque is reduced to zero between these two */
#define V_REGEN_B 54.0f
#define V_OV 57.0f             /* PWM off */
#define V_UV 18.0f
#define T_DERATE_C 80.0f
#define T_TRIP_C 100.0f
#define CMD_TIMEOUT_MS 50
#define ALIGN_MS 1000
typedef struct {
  bool sto_a, sto_b, nfault, pgood, enc_ok, sensors_ok;
  bool cmd_enable, cmd_clear;
  uint32_t cmd_age_ms;
  uint32_t isr_trips;          /* F_* bits latched by the control interrupt */
  uint32_t motion_trips;       /* F_* bits from the position/speed loop */
  bool align_ok;               /* the rotor followed the alignment field by a quarter turn, in the right direction */
  float vbus, temp_c, i_abs_max;
} inputs_t;
typedef struct {
  state_t st;
  uint32_t faults, t_state_ms;
  float i2t;                   /* 0..1: thermal budget used by current above I_CONT_A */
  bool aligned, need_disable;
} safety_t;
typedef struct { bool pwm_on, brake_release; } outputs_t;
void safety_init(safety_t *s);
outputs_t safety_step_1ms(safety_t *s, const inputs_t *in);
/* field angle during alignment: a quarter turn back, then a slow sweep to zero (a rotor sitting at 180 degrees gets no torque
   from a fixed field, and the sweep also shows that it follows) */
float align_angle(uint32_t t_ms);
float safety_limit_iq(const safety_t *s, float iq, float speed, float vbus, float temp_c);
#endif
