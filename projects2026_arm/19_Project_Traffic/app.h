/*
 * app.h - THE PLUG-IN INTERFACE for Adaptive Traffic Intersection.
 *
 * Keeps the lesson 19 contract: app_init, app_step, app_draw, app_telemetry,
 * plus app_led_mask() for task_leds and shell inspection helpers.
 *
 * Pure C rules apply to app.c, sim.c, ctrl.c, ui.c: no MCU headers, no os_*(),
 * no floats, no malloc, time only via dt_ms.
 */
#ifndef APP_H
#define APP_H

#include <stddef.h>
#include <stdint.h>
#include "pad.h"
#include "sim.h"
#include "ctrl.h"

#define APP_NAME       "traffic"
#define APP_PERIOD_MS  20u         /* app_step() rate: 50 Hz                 */

void app_init(uint32_t seed);
void app_step(uint32_t dt_ms, const pad_t *pad);
void app_draw(void);
int  app_telemetry(char *body, size_t n);

/* ---- provided BY THE PLATFORM, called by the app ------------------------ */
void app_sound(uint32_t hz, uint32_t ms);

/* ---- read-only & shell/LED views (called under app_lock) ---------------- */
typedef struct {
    sim_t    sim;
    ctrl_t   ctrl;
    uint32_t time_ms;
    uint32_t last_fixed_wait_ms;   /* snapshot when leaving FIXED mode       */
    uint32_t last_adapt_wait_ms;   /* snapshot when leaving ADAPTIVE mode    */
    uint8_t  prev_joy_ns;          /* edge latches for joystick spawning     */
    uint8_t  prev_joy_ew;
    uint8_t  prev_joy_scen;
    uint32_t base_seed;
} app_state_t;

const app_state_t *app_state(void);
uint8_t            app_led_mask(void);

/* Shell control hooks (called under app_lock). */
void app_set_mode(ctrl_mode_t mode);
void app_set_scenario(sim_scenario_t scen);
void app_spawn(int ns, int ew, int ped);

#endif
