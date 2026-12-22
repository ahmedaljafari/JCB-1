#include <stdint.h>
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);
/* the compiler may call these two even without a C library */
__attribute__((optimize("no-tree-loop-distribute-patterns"))) void *memset(void *d, int c, unsigned n) { uint8_t *p = d; while (n--) *p++ = (uint8_t)c; return d; }
__attribute__((optimize("no-tree-loop-distribute-patterns"))) void *memcpy(void *d, const void *s, unsigned n) { uint8_t *p = d; const uint8_t *q = s; while (n--) *p++ = *q++; return d; }
void adc1_2_isr(void);
void systick_isr(void);
/* any fault: gate outputs off (TIM1 MOE), then wait for the external watchdog to reset the MCU and drop DRV_EN */
static void fault(void) { *(volatile uint32_t *)0x40012C44u &= ~(1u << 15); for (;;) {} }
void reset_handler(void) {
  for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
  for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
  main();
  for (;;) {}
}
__attribute__((section(".vectors"), used)) void (*const vectors[16 + 102])(void) = {
  (void (*)(void))&_estack, reset_handler, fault, fault, fault, fault, fault, 0, 0, 0, 0, fault, fault, 0, fault, systick_isr,
  [16 ... 16 + 101] = fault, [16 + 18] = adc1_2_isr,
};
