/* BiSS-C joint encoder frame, force/torque calibration, and the settings block kept in flash. Pure, tested on the PC. */
#ifndef SENSORS_H
#define SENSORS_H
#include <stdbool.h>
#include <stdint.h>
#include "motion.h"
/* BiSS-C: idle 1s, ack 0s, start 1, CDS 0, position MSB first, error and warning (both active low), CRC6 (0x43, inverted) */
#define BISS_BYTES 10
typedef struct { uint32_t pos; bool err, warn; } biss_t;
uint8_t biss_crc6(uint32_t pos, int bits, bool nerr, bool nwarn);
bool biss_parse(const uint8_t *b, int nbytes, int bits, biss_t *out);
float unwrap_rad(float now, float prev);               /* now + 2 pi k, nearest to prev */

typedef struct {
  uint32_t magic;
  float theta_offset;              /* electrical angle of the encoder zero */
  uint32_t aligned;
  float joint_zero;                /* rad */
  float motion[P_COUNT];
  float ft_zero[6], ft_m[36];      /* wrench = ft_m * (bridge ratio - ft_zero), row by row, N and Nm per V/V */
  uint32_t crc;
} settings_t;
_Static_assert(sizeof(settings_t) % 8 == 0, "flash is written 8 bytes at a time");
#define SETTINGS_MAGIC 0x4A434201u
void settings_default(settings_t *s);
uint32_t settings_crc(const settings_t *s);
bool settings_ok(const settings_t *s);
/* raw: the 8 ADC channels (0..5 bridges at gain 32, 7 excitation / 3 at gain 1). false if the excitation is missing */
bool ft_ratio(const int32_t raw[8], float ratio[6]);
void ft_wrench(const settings_t *s, const float ratio[6], float w[6]);
#endif
