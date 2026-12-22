/* Only the STM32G474 registers this firmware uses. Addresses, offsets, AFs and bit positions of the blocks below were
   checked against ST's stm32g474xx.h on 2026-12-22, except those marked (RM), the FDCAN message-RAM offsets, and TIM1 CMS/MMS
   and the ADC trigger number in main.c: written from the RM0440 layout, compare them by hand. */
#ifndef REGS_H
#define REGS_H
#include <stdint.h>
#define R32(a) (*(volatile uint32_t *)(a))
#define R16(a) (*(volatile uint16_t *)(a))
#define R8(a) (*(volatile uint8_t *)(a))
#define RCC 0x40021000u
#define RCC_CR R32(RCC + 0x00)
#define RCC_CFGR R32(RCC + 0x08)
#define RCC_PLLCFGR R32(RCC + 0x0C)
#define RCC_AHB2ENR R32(RCC + 0x4C)
#define RCC_APB1ENR1 R32(RCC + 0x58)
#define RCC_APB2ENR R32(RCC + 0x60)
#define RCC_CCIPR R32(RCC + 0x88)
#define PWR_CR5 R32(0x40007080u)
#define FLASH_ACR R32(0x40022000u)
#define FLASH_KEYR R32(0x40022008u)
#define FLASH_SR R32(0x40022010u)
#define FLASH_CR R32(0x40022014u)
#define FLASH_OPTR R32(0x40022020u)
#define GPIO(p) (0x48000000u + 0x400u * (p))                 /* A = 0, B = 1, C = 2 */
#define TIM1 0x40012C00u
#define TIM8 0x40013400u
#define SPI1 0x40013000u
#define SPI2 0x40003800u
#define SPI3 0x40003C00u
#define ADC1 0x50000000u
#define ADC2 0x50000100u
#define ADC12_CCR R32(0x50000308u)                            /* (RM) */
#define FDCAN1 0x40006400u
#define SRAMCAN1 0x4000A400u
#define NVIC_ISER0 R32(0xE000E100u)
#define NVIC_IPR(n) R8(0xE000E400u + (n))
#define SYST_CSR R32(0xE000E010u)
#define SYST_RVR R32(0xE000E014u)
#define SYST_CVR R32(0xE000E018u)
#define SCB_CPACR R32(0xE000ED88u)
#endif
