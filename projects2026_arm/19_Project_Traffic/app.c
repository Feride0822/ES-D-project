/*
 * app.c - Maps board controls into the pure-C traffic model and controller.
 */
#include <stdio.h>
#include <string.h>
#include "app.h"
#include "ui.h"

#define APP_DEFAULT_SEED 0x01234567u
#define APP_MAX_DEMAND   1000

static app_state_t state;

static uint16_t clamp_demand(int16_t demand)
{
    if (demand < 0) {
        return 0u;
    }
    if (demand > APP_MAX_DEMAND) {
        return APP_MAX_DEMAND;
    }
    return (uint16_t)demand;
}

static void remember_active_wait(void)
{
    uint32_t average = sim_avg_all_wait_ms(&state.sim);
    if (state.ctrl.mode == MODE_FIXED) {
        state.last_fixed_wait_ms = average;
    } else {
        state.last_adapt_wait_ms = average;
    }
}

static void restart_run(uint32_t seed)
{
    sim_scenario_t scenario = (sim_scenario_t)state.sim.scenario;
    uint16_t demand = state.sim.demand_knob;
    ctrl_mode_t mode = (ctrl_mode_t)state.ctrl.mode;

    sim_init(&state.sim, seed, scenario, demand);
    ctrl_set_mode(&state.ctrl, mode);
    state.time_ms = 0u;
    state.prev_joy_ns = 0u;
    state.prev_joy_ew = 0u;
    state.prev_joy_scen = 0u;
}

const app_state_t *app_state(void)
{
    return &state;
}

uint8_t app_led_mask(void)
{
    return ctrl_leds(&state.ctrl);
}

void app_init(uint32_t seed)
{
    memset(&state, 0, sizeof state);
    state.base_seed = seed == 0u ? APP_DEFAULT_SEED : seed;
    sim_init(&state.sim, state.base_seed, SCEN_BALANCED, 500u);
    ctrl_init(&state.ctrl, MODE_ADAPTIVE);
}

void app_set_mode(ctrl_mode_t mode)
{
    if ((mode != MODE_FIXED && mode != MODE_ADAPTIVE) ||
        state.ctrl.mode == (uint8_t)mode) {
        return;
    }

    remember_active_wait();
    sim_scenario_t scenario = (sim_scenario_t)state.sim.scenario;
    uint16_t demand = state.sim.demand_knob;
    sim_init(&state.sim, state.base_seed, scenario, demand);
    ctrl_set_mode(&state.ctrl, mode);
    state.time_ms = 0u;
    state.prev_joy_ns = 0u;
    state.prev_joy_ew = 0u;
    state.prev_joy_scen = 0u;
}

void app_set_scenario(sim_scenario_t scenario)
{
    if (scenario >= SCEN_COUNT) {
        return;
    }

    sim_init(&state.sim, state.base_seed, scenario, state.sim.demand_knob);
    ctrl_mode_t mode = (ctrl_mode_t)state.ctrl.mode;
    ctrl_set_mode(&state.ctrl, mode);
    state.time_ms = 0u;
    state.last_fixed_wait_ms = 0u;
    state.last_adapt_wait_ms = 0u;
    state.prev_joy_ns = 0u;
    state.prev_joy_ew = 0u;
    state.prev_joy_scen = 0u;
}

void app_spawn(int ns, int ew, int ped)
{
    if (ns > 0) {
        sim_add_veh_ns(&state.sim, (uint8_t)(ns > UINT8_MAX ? UINT8_MAX : ns));
    }
    if (ew > 0) {
        sim_add_veh_ew(&state.sim, (uint8_t)(ew > UINT8_MAX ? UINT8_MAX : ew));
    }
    if (ped > 0) {
        sim_add_ped(&state.sim, (uint8_t)(ped > UINT8_MAX ? UINT8_MAX : ped));
    }
}

void app_emergency(int north_south)
{
    ctrl_emergency(&state.ctrl, north_south);
    app_sound(1500u, 200u);
}

void app_step(uint32_t dt_ms, const pad_t *pad)
{
    if (pad == 0) {
        return;
    }

    if (pad->pressed & PAD_B) {
        remember_active_wait();
        restart_run(state.base_seed);
        app_sound(440u, 70u);
        return;
    }

    if (pad->pressed & PAD_A) {
        ctrl_mode_t next = state.ctrl.mode == MODE_ADAPTIVE ?
                           MODE_FIXED : MODE_ADAPTIVE;
        app_set_mode(next);
        app_sound(next == MODE_ADAPTIVE ? 980u : 520u, 60u);
    }
    if (pad->pressed & PAD_SEL) {
        sim_add_ped(&state.sim, 1u);
        app_sound(1320u, 40u);
    }

    uint8_t joy_ns = (uint8_t)(pad->y > 40);
    uint8_t joy_ew = (uint8_t)(pad->x > 40);
    uint8_t joy_scen = (uint8_t)(pad->y < -40);
    if (joy_ns && !state.prev_joy_ns) {
        sim_add_veh_ns(&state.sim, 2u);
        app_sound(700u, 20u);
    }
    if (joy_ew && !state.prev_joy_ew) {
        sim_add_veh_ew(&state.sim, 2u);
        app_sound(760u, 20u);
    }
    if (joy_scen && !state.prev_joy_scen) {
        sim_scenario_t next = (sim_scenario_t)((state.sim.scenario + 1u) %
                                               SCEN_COUNT);
        app_set_scenario(next);
        app_sound(600u, 45u);
    }
    state.prev_joy_ns = joy_ns;
    state.prev_joy_ew = joy_ew;
    state.prev_joy_scen = joy_scen;

    if (pad->adc_ok) {
        state.sim.demand_knob = clamp_demand(pad->knob);
    }

    state.time_ms += dt_ms;

    ctrl_walk_t previous_walk = ctrl_walk(&state.ctrl);
    ctrl_step(&state.ctrl, &state.sim, dt_ms);
    if (ctrl_walk(&state.ctrl) == CTRL_WALK_ON && previous_walk != CTRL_WALK_ON) {
        app_sound(1100u, 50u);
    }

    sim_step(&state.sim, dt_ms,
             state.ctrl.phase == PH_NS_GREEN,
             state.ctrl.phase == PH_EW_GREEN,
             ctrl_walk(&state.ctrl) == CTRL_WALK_ON);
}

void app_draw(void)
{
    ui_draw(&state);
}

int app_telemetry(char *body, size_t capacity)
{
    if (body == 0 || capacity == 0u) {
        return 0;
    }

    uint32_t average = sim_avg_all_wait_ms(&state.sim);
    uint32_t remaining_ds = ctrl_remaining_ms(&state.ctrl) / 100u;
    uint32_t fixed = state.ctrl.mode == MODE_FIXED ?
                     average : state.last_fixed_wait_ms;
    uint32_t adaptive = state.ctrl.mode == MODE_ADAPTIVE ?
                        average : state.last_adapt_wait_ms;

    return snprintf(body, capacity,
                    "TRAF,%lu,%u,%u,%u,%lu,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%lu,%u,%u,%u",
                    (unsigned long)state.time_ms,
                    (unsigned)state.ctrl.mode,
                    (unsigned)state.sim.scenario,
                    (unsigned)state.ctrl.phase,
                    (unsigned long)remaining_ds,
                    (unsigned)state.sim.q_ns,
                    (unsigned)state.sim.q_ew,
                    (unsigned)state.sim.q_ped,
                    (unsigned)state.sim.ped_req,
                    (unsigned long)average,
                    (unsigned long)state.sim.max_wait_ms,
                    (unsigned long)(state.sim.served_veh + state.sim.served_ped),
                    (unsigned long)fixed,
                    (unsigned long)adaptive,
                    (unsigned)ctrl_walk(&state.ctrl),
                    (unsigned)state.sim.q_ped_ns,
                    (unsigned)state.ctrl.emergency);
}
