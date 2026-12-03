/*
 * ctrl.h - Traffic signal FSM and Fixed vs Adaptive timing controller.
 *
 * Pure C (no MCU headers, no RTOS, no floats).
 */
#ifndef CTRL_H
#define CTRL_H

#include <stdint.h>
#include "sim.h"
#include "leds.h"

typedef enum {
    MODE_FIXED    = 0,
    MODE_ADAPTIVE = 1,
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

/* Timing constants (ms). */
#define CTRL_FIXED_GREEN_MS    10000u
#define CTRL_FIXED_PED_MS       5000u
#define CTRL_YELLOW_MS          2000u
#define CTRL_ALL_RED_MS         1000u
#define CTRL_PED_CLEAR_MS       2000u

#define CTRL_ADAPT_MIN_GREEN_MS 5000u
#define CTRL_ADAPT_MAX_GREEN_MS 18000u
#define CTRL_ADAPT_EXTEND_MS    2000u
#define CTRL_ADAPT_STARVE_MS    18000u

typedef struct {
    uint8_t  mode;          /* ctrl_mode_t                                  */
    uint8_t  phase;         /* ctrl_phase_t                                 */
    uint32_t phase_ms;      /* elapsed ms in current phase                  */
    uint32_t target_ms;     /* planned/current phase target duration (ms)   */
    uint32_t cycles;        /* completed signal cycles                      */
    uint32_t ped_skips;     /* pedestrian phases skipped by adaptive mode   */
    uint32_t gap_outs;      /* early green terminations when lane emptied   */
} ctrl_t;

void         ctrl_init(ctrl_t *c, ctrl_mode_t mode);
void         ctrl_set_mode(ctrl_t *c, ctrl_mode_t mode);
void         ctrl_step(ctrl_t *c, sim_t *sim, uint32_t dt_ms);
uint32_t     ctrl_remaining_ms(const ctrl_t *c);
uint8_t      ctrl_leds(const ctrl_t *c);
const char  *ctrl_phase_name(ctrl_phase_t ph);
const char  *ctrl_mode_name(ctrl_mode_t mode);

#endif
