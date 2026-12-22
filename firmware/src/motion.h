/* Position and speed control on top of the current loop, 1 kHz. Pure logic: also built and tested on the PC.
   Joint quantities are in rad and rad/s after the gearbox; motor speed is before it. */
#ifndef MOTION_H
#define MOTION_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { MODE_TORQUE, MODE_SPEED, MODE_POSITION } motion_mode_t;
enum { P_GEAR, P_KP_POS, P_KP_V, P_KI_V, P_V_MAX, P_A_MAX, P_POS_MIN, P_POS_MAX, P_FOLLOW, P_COUNT };
extern const float motion_default[P_COUNT];
bool motion_param_ok(int i, float v);
bool motion_params_ok(const float p[P_COUNT]);
typedef struct {
  float p[P_COUNT];
  motion_mode_t mode;
  bool active;
  float pos_ref, v_ref, integ;     /* profile position and speed (joint), speed integrator (A) */
} motion_t;
typedef struct { motion_mode_t mode; float target, iq_ff; bool pos_ok; float pos, motor_speed, iq_limit; } motion_in_t;
void motion_init(motion_t *m);
void motion_stop(motion_t *m);
/* returns iq (A); sets *trips to safety F_* bits */
float motion_step_1ms(motion_t *m, const motion_in_t *in, uint32_t *trips);
#endif
