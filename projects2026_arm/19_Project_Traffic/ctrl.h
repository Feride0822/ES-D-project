/*
 * ctrl.h - Fixed/adaptive traffic signal state machine.
 *
 * This module is portable C: it depends only on the demand model and the
 * logical LED bit definitions, not on STM32 registers or the RTOS.
 */
#ifndef TRAFFIC_CTRL_H
#define TRAFFIC_CTRL_H

#include <stdint.h>
#include "sim.h"
#include "leds.h"

typedef enum {
    MODE_FIXED = 0,
    MODE_ADAPTIVE = 1
} ctrl_mode_t;

typedef enum {
    PH_NS_GREEN = 0,
    PH_NS_YELLOW,
    PH_ALL_RED_NS,
    PH_EW_GREEN,
    PH_EW_YELLOW,
    PH_ALL_RED_EW,
    PH_PED_WALK,
    PH_PED_CLEAR,
    PH_COUNT
} ctrl_phase_t;

#define CTRL_FIXED_GREEN_MS       10000u
#define CTRL_FIXED_PED_MS          5000u
#define CTRL_YELLOW_MS             2000u
#define CTRL_ALL_RED_MS            1000u
#define CTRL_PED_CLEAR_MS          2000u

#define CTRL_ADAPT_MIN_GREEN_MS    5000u
#define CTRL_ADAPT_MAX_GREEN_MS   18000u
#define CTRL_ADAPT_EXTEND_MS       2000u
#define CTRL_ADAPT_STARVE_MS      18000u
#define CTRL_ADAPT_STARVE_GREEN_MS 10000u
#define CTRL_ADAPT_PED_WAIT_MS     8000u
#define CTRL_ADAPT_PED_SHORT_MS    3000u
#define CTRL_ADAPT_PED_LONG_MS     5000u
#define CTRL_ADAPT_PED_BATCH       3u

typedef struct {
    uint8_t mode;
    uint8_t phase;
    uint32_t phase_ms;
    uint32_t target_ms;
    uint32_t cycles;
    uint32_t ped_skips;
    uint32_t gap_outs;
} ctrl_t;

void ctrl_init(ctrl_t *ctrl, ctrl_mode_t mode);
void ctrl_set_mode(ctrl_t *ctrl, ctrl_mode_t mode);
void ctrl_step(ctrl_t *ctrl, sim_t *sim, uint32_t dt_ms);
uint32_t ctrl_remaining_ms(const ctrl_t *ctrl);
uint8_t ctrl_leds(const ctrl_t *ctrl);
const char *ctrl_phase_name(ctrl_phase_t phase);
const char *ctrl_mode_name(ctrl_mode_t mode);

#endif
