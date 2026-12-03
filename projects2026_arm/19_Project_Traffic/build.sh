#!/usr/bin/env sh
# Build 19_Project_Traffic firmware on macOS/Linux using arm-none-eabi-gcc
# and the repository's vendored CMSIS + newlib-nano libraries.
set -e
cd "$(dirname "$0")"

ROOT="../.."
ARM_LIB="$ROOT/tools/arm-toolchain/arm-none-eabi/lib/thumb/v6-m/nofp"
ARM_INC="$ROOT/tools/arm-toolchain/arm-none-eabi/include"
CMSIS="$ROOT/tools/cmsis"
LIBS="retarget os uart proto i2c oled adc pad beep keys kbd mirror"

SRCS=""
for f in *.c; do
    SRCS="$SRCS $f"
done
SRCS="$SRCS ../_startup/c031c6/startup.c"
for l in $LIBS; do
    SRCS="$SRCS ../_lib/${l}.c"
done

arm-none-eabi-gcc \
    -mcpu=cortex-m0plus -mthumb -mfloat-abi=soft -DSTM32C031xx \
    -Os -g3 -std=c11 -Wall -Wextra \
    -ffunction-sections -fdata-sections \
    -isystem "$ARM_INC" \
    -L"$ARM_LIB" -B"$ARM_LIB" \
    -I. -I"$CMSIS/Core/Include" -I"$CMSIS/Device/ST/STM32C0xx/Include" -I../_lib \
    $SRCS \
    --specs="$ARM_LIB/nano.specs" \
    -T../_startup/c031c6/link.ld \
    -Wl,--gc-sections -Wl,-Map=Main.map -Wl,--print-memory-usage \
    -o Main.elf -lm

arm-none-eabi-objcopy -O ihex Main.elf Main.hex
arm-none-eabi-objcopy -O binary Main.elf Main.bin
arm-none-eabi-size -A Main.elf
echo "Build OK: Main.elf, Main.hex, Main.bin"
