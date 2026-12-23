/* Encoding helpers for the SPI parts and the CAN-FD frames. Pure functions, tested on the PC. */
#ifndef PROTO_H
#define PROTO_H
#include <stdbool.h>
#include <stdint.h>
/* AS5047P: 14-bit data, bit 14 = read, bit 15 = even parity */
static inline uint16_t even_parity16(uint16_t v) { uint16_t p = v & 0x7FFF, x = p; x ^= x >> 8; x ^= x >> 4; x ^= x >> 2; x ^= x >> 1; return p | (uint16_t)((x & 1) << 15); }
#define AS5047_ANGLECOM 0x3FFF
static inline uint16_t as5047_read(uint16_t addr) { return even_parity16(0x4000 | addr); }
static inline bool as5047_ok(uint16_t rx) { return even_parity16(rx) == rx && !(rx & 0x4000); }     /* bit 14 = error flag */
/* An all-zero frame is a valid angle 0, but also what a dead MISO line gives: accept it only next to the last good angle */
static inline bool as5047_angle_ok(uint16_t rx, uint16_t last) { return as5047_ok(rx) && (rx != 0 || last < 256 || last > 16384 - 256); }
/* DRV8353RS: bit 15 = read, 14..11 address, 10..0 data */
static inline uint16_t drv_write(uint8_t a, uint16_t d) { return (uint16_t)((a & 15) << 11 | (d & 0x7FF)); }
static inline uint16_t drv_read(uint8_t a) { return (uint16_t)(0x8000 | (a & 15) << 11); }
/* ADS131M08: 24-bit words, two's complement; WREG = 011a aaaa annn nnnn (n = registers - 1) */
static inline int32_t ads_word(const uint8_t *b) { int32_t v = (int32_t)((uint32_t)b[0] << 16 | (uint32_t)b[1] << 8 | b[2]); return v & 0x800000 ? v - 0x1000000 : v; }
static inline uint16_t ads_wreg(uint8_t a, uint8_t n) { return (uint16_t)(0x6000 | (a & 63) << 7 | ((n - 1) & 127)); }
static inline uint16_t ads_rreg(uint8_t a, uint8_t n) { return (uint16_t)(0xA000 | (a & 63) << 7 | ((n - 1) & 127)); }
/* CAN-FD, 1/5 Mbit/s, little endian. Command 0x100+node, 16 bytes; settings 0x200+node, 8 bytes; status 0x180+node, 32 bytes;
   joint and force status 0x280+node, 48 bytes. The last byte of each received frame is NOT(XOR of the others). */
static inline bool finite_f(float v) { return v - v == 0.0f; }
static inline bool frame_ok(const uint8_t *d, unsigned n) { uint8_t x = 0; for (unsigned i = 0; i + 1 < n; i++) x ^= d[i]; return (d[n - 1] ^ x) == 0xFF; }
static inline float get_f(const uint8_t *p) { float v; uint8_t *q = (uint8_t *)&v; for (int i = 0; i < 4; i++) q[i] = p[i]; return v; }
static inline void put_f(uint8_t *p, float v) { const uint8_t *q = (const uint8_t *)&v; for (int i = 0; i < 4; i++) p[i] = q[i]; }
typedef struct { bool enable, clear; uint8_t seq, mode; float target, iq_ff; } cmd_t;      /* target: A, rad/s or rad by mode */
static inline bool cmd_decode(const uint8_t *d, unsigned len, cmd_t *c) {
  if (len != 16 || !frame_ok(d, 16) || d[2] > 2) return false;
  float t = get_f(d + 4), ff = get_f(d + 8);
  if (!finite_f(t) || !finite_f(ff)) return false;
  *c = (cmd_t){d[0] & 1, d[0] & 2, d[1], d[2], t, ff};
  return true;
}
enum { OP_FT_TARE = 1, OP_FT_MATRIX, OP_JOINT_ZERO, OP_SAVE, OP_FORGET_ALIGN, OP_PARAM };
typedef struct { uint8_t op, index; float value; } set_t;
static inline bool set_decode(const uint8_t *d, unsigned len, set_t *c) {
  if (len != 8 || !frame_ok(d, 8) || d[0] < OP_FT_TARE || d[0] > OP_PARAM) return false;
  *c = (set_t){d[0], d[1], get_f(d + 2)};
  return finite_f(c->value);
}
static inline unsigned dlc_bytes(uint32_t dlc) { static const uint8_t n[] = {12, 16, 20, 24, 32, 48, 64}; return dlc < 9 ? dlc : n[dlc - 9]; }
static inline void put16(uint8_t *p, int32_t v) { if (v > 32767) v = 32767; if (v < -32768) v = -32768; p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void put_count16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }     /* wraps; put16 saturates */
#endif
