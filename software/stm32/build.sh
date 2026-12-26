#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -O2 -std=c11 -Wall -Wextra -ffunction-sections -fdata-sections -DSTM32F407xx -IDrivers/CMSIS/Include -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -Tstm32f407ze.ld src/can_arm_motor.c src/startup_stm32f407xx.s -Wl,--gc-sections -nostartfiles -nostdlib -lgcc -o build/can_arm_motor.elf
arm-none-eabi-size build/can_arm_motor.elf
