#include "sensors.h"

uint8_t biss_crc6(uint32_t pos, int bits, bool nerr, bool nwarn) {
  uint32_t crc = 0;
  for (int i = bits + 1; i >= 0; i--) {
    uint32_t d = i >= 2 ? pos >> (i - 2) & 1u : i == 1 ? nerr : nwarn;
    crc = (crc << 1) ^ (((crc >> 5) ^ d) & 1u ? 0x43u : 0u);
    crc &= 0x3Fu;
  }
  return (uint8_t)(~crc & 0x3Fu);
}
static int bit(const uint8_t *b, int i) { return b[i >> 3] >> (7 - (i & 7)) & 1; }
bool biss_parse(const uint8_t *b, int nbytes, int bits, biss_t *out) {
  int n = nbytes * 8, i = 0;
  while (i < n && bit(b, i)) i++;                      /* idle */
  if (i == 0 || i == n) return false;                  /* line stuck low or no encoder */
  while (i < n && !bit(b, i)) i++;                     /* ack */
  i += 2;                                              /* start, CDS */
  if (i + bits + 8 > n) return false;
  uint32_t p = 0, c = 0;
  for (int k = 0; k < bits; k++) p = p << 1 | (uint32_t)bit(b, i++);
  bool ne = bit(b, i++), nw = bit(b, i++);
  for (int k = 0; k < 6; k++) c = c << 1 | (uint32_t)bit(b, i++);
  if (c != biss_crc6(p, bits, ne, nw)) return false;
  *out = (biss_t){p, !ne, !nw};
  return true;
}
float unwrap_rad(float now, float prev) {
  const float T = 6.28318530718f;
  float d = now - prev;
  while (d > T / 2) d -= T;
  while (d < -T / 2) d += T;
  return prev + d;
}

void settings_default(settings_t *s) {
  *s = (settings_t){.magic = SETTINGS_MAGIC};
  for (int i = 0; i < P_COUNT; i++) s->motion[i] = motion_default[i];
  for (int i = 0; i < 6; i++) s->ft_m[7 * i] = 1.0f;   /* uncalibrated: wrench = plain ratio */
}
uint32_t settings_crc(const settings_t *s) {
  const uint8_t *b = (const uint8_t *)s;
  uint32_t c = 0xFFFFFFFFu;
  for (unsigned i = 0; i < sizeof *s - 4; i++) {
    c ^= b[i];
    for (int k = 0; k < 8; k++) c = c >> 1 ^ (c & 1u ? 0xEDB88320u : 0u);
  }
  return ~c;
}
bool settings_ok(const settings_t *s) { return s->magic == SETTINGS_MAGIC && s->crc == settings_crc(s) && motion_params_ok(s->motion); }

bool ft_ratio(const int32_t raw[8], float r[6]) {
  float exc = (float)raw[7] * 3.0f;
  if (exc < 1.2f * 8388608.0f) return false;           /* under 1.44 V of 2.5 V */
  for (int i = 0; i < 6; i++) {
    if (raw[i] > 8380000 || raw[i] < -8380000) return false;               /* clipped: overload or broken wire */
    r[i] = (float)raw[i] / (32.0f * exc);
  }
  return true;
}
void ft_wrench(const settings_t *s, const float r[6], float w[6]) {
  for (int i = 0; i < 6; i++) {
    w[i] = 0;
    for (int k = 0; k < 6; k++) w[i] += s->ft_m[6 * i + k] * (r[k] - s->ft_zero[k]);
  }
}
