/*
 * app.h - Portable application interface for the traffic intersection.
 */
#ifndef TRAFFIC_APP_H
#define TRAFFIC_APP_H

#include <stddef.h>
#include <stdint.h>
#include "pad.h"
#include "sim.h"
#include "ctrl.h"

#define APP_NAME       "traffic"
#define APP_PERIOD_MS  20u

void app_init(uint32_t seed);
void app_step(uint32_t dt_ms, const pad_t *pad);
void app_draw(void);
int app_telemetry(char *body, size_t capacity);

void app_sound(uint32_t hz, uint32_t duration_ms);

typedef struct {
    sim_t sim;
    ctrl_t ctrl;
    uint32_t time_ms;
    uint32_t last_fixed_wait_ms;
    uint32_t last_adapt_wait_ms;
    uint8_t prev_joy_ns;
    uint8_t prev_joy_ew;
    uint8_t prev_joy_scen;
    uint32_t base_seed;
} app_state_t;

const app_state_t *app_state(void);
uint8_t app_led_mask(void);

void app_set_mode(ctrl_mode_t mode);
void app_set_scenario(sim_scenario_t scenario);
void app_spawn(int ns, int ew, int ped);
void app_emergency(int north_south);

#endif
