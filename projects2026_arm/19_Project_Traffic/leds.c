/*
 * leds.c - Hardware GPIO driver for the 8 traffic-signal LEDs on GPIOB.
 *
 * Owned exclusively by task_leds in Main.c (one owner per peripheral/pins).
 * Uses BSRR for atomic single-store updates without touching PB3..PB5 (buttons)
 * or PB8..PB9 (I2C1).
 */
#include "stm32c031xx.h"
#include "gpio.h"
#include "leds.h"

static const uint8_t led_pins[8] = {
    0u,   /* bit 0: LED_NS_R  -> PB0  */
    1u,   /* bit 1: LED_NS_Y  -> PB1  */
    2u,   /* bit 2: LED_NS_G  -> PB2  */
    6u,   /* bit 3: LED_EW_R  -> PB6  */
    7u,   /* bit 4: LED_EW_Y  -> PB7  */
    10u,  /* bit 5: LED_EW_G  -> PB10 */
    11u,  /* bit 6: LED_PED_R -> PB11 */
    12u,  /* bit 7: LED_PED_G -> PB12 */
};

void leds_init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
    for (uint32_t i = 0; i < 8u; i++) {
        pin_mode(GPIOB, led_pins[i], MODE_OUTPUT);
    }
    leds_write(LED_SAFE_ALL_RED);
}

void leds_write(uint8_t mask)
{
    uint32_t bsrr = 0;
    for (uint32_t i = 0; i < 8u; i++) {
        uint32_t bit = 1u << led_pins[i];
        bsrr |= (mask & (1u << i)) ? bit : (bit << 16u);
    }
    GPIOB->BSRR = bsrr;
}
