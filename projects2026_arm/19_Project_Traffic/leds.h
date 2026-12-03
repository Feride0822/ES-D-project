/*
 * leds.h - Traffic-signal LED bitmask and GPIO driver (GPIOB)
 *
 * Bit definitions live here so pure-C logic (ctrl.c) can compute the safe
 * 8-LED state without including stm32c031xx.h.  The hardware functions
 * (leds_init, leds_write) are implemented in leds.c for the STM32 target.
 *
 * Pin map on Nucleo-C031C6 (all free on the app board):
 *   PB0  : N-S Red        PB6  : E-W Red        PB11 : Ped Don't-Walk (Red)
 *   PB1  : N-S Yellow     PB7  : E-W Yellow     PB12 : Ped Walk (Green)
 *   PB2  : N-S Green      PB10 : E-W Green
 */
#ifndef LEDS_H
#define LEDS_H

#include <stdint.h>

enum {
    LED_NS_R  = 1u << 0,
    LED_NS_Y  = 1u << 1,
    LED_NS_G  = 1u << 2,
    LED_EW_R  = 1u << 3,
    LED_EW_Y  = 1u << 4,
    LED_EW_G  = 1u << 5,
    LED_PED_R = 1u << 6,
    LED_PED_G = 1u << 7,
};

#define LED_SAFE_ALL_RED  (LED_NS_R | LED_EW_R | LED_PED_R)

void leds_init(void);
void leds_write(uint8_t mask);

#endif
