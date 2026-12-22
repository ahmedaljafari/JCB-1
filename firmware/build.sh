#!/bin/bash
# Build the firmware and run its PC tests.  ARMGCC / HOSTGCC may point to the two compilers' bin folders.
set -e
cd "$(dirname "$0")"; mkdir -p build
PATH="${HOSTGCC:+$HOSTGCC:}${ARMGCC:+$ARMGCC:}$PATH"
gcc -O2 -Wall -Wextra test/test_host.c src/foc.c src/safety.c src/motion.c src/sensors.c -o build/test_host -lm && build/test_host
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O2 -std=gnu11 -Wall -Wextra -Wno-override-init \
  -ffreestanding -nostartfiles -nostdlib -T stm32g474re.ld -Wl,-Map=build/jcb1.map src/*.c -lgcc -o build/jcb1.elf
arm-none-eabi-objcopy -O binary build/jcb1.elf build/jcb1.bin; arm-none-eabi-objcopy -O ihex build/jcb1.elf build/jcb1.hex
arm-none-eabi-size build/jcb1.elf
