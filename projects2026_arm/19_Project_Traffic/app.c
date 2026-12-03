/*
 * app.c - Adaptive Traffic Intersection application glue.
 *
 * Connects the platform's controls (pad_t) to the traffic demand simulator
 * (sim.c) and signal controller (ctrl.c).  Rendering lives in ui.c.
 */
#include <stdio.h>
#include "app.h"
#include "ui.h"

static app_state_t s;

const app_state_t *app_state(void) { return &s; }

uint8_t app_led_mask(void)
{
    return ctrl_leds(&s.ctrl);
}

static void snapshot_active_mode(void)
{
    uint32_t avg = sim_avg_all_wait_ms(&s.sim);
    if (s.ctrl.mode == MODE_FIXED) {
        s.last_fixed_wait_ms = avg;
    } else {
        s.last_adapt_wait_ms = avg;
    }
}

void app_init(uint32_t seed)
{
    s.base_seed = seed ? seed : 0x1234567u;
    s.time_ms = 0u;
    s.last_fixed_wait_ms = 0u;
    s.last_adapt_wait_ms = 0u;
    s.prev_joy_ns = s.prev_joy_ew = s.prev_joy_scen = 0u;
    sim_init(&s.sim, s.base_seed, SCEN_BALANCED, 500u);
    ctrl_init(&s.ctrl, MODE_ADAPTIVE);
}

void app_set_mode(ctrl_mode_t mode)
{
    if ((ctrl_mode_t)s.ctrl.mode == mode) { return; }
    snapshot_active_mode();
    ctrl_set_mode(&s.ctrl, mode);
    sim_reset_stats(&s.sim, s.base_seed);
    s.time_ms = 0u;
}

void app_set_scenario(sim_scenario_t scen)
{
    if (scen >= SCEN_COUNT) { return; }
    sim_set_scenario(&s.sim, scen);
    sim_reset_stats(&s.sim, s.base_seed);
    ctrl_set_mode(&s.ctrl, (ctrl_mode_t)s.ctrl.mode);
    s.time_ms = 0u;
}

void app_spawn(int ns, int ew, int ped)
{
    if (ns > 0)  { sim_add_veh_ns(&s.sim, (uint8_t)ns); }
    if (ew > 0)  { sim_add_veh_ew(&s.sim, (uint8_t)ew); }
    if (ped > 0) { sim_add_ped(&s.sim, (uint8_t)ped); }
}

void app_step(uint32_t dt_ms, const pad_t *pad)
{
    if (pad->pressed & PAD_B) {
        ctrl_mode_t keep_mode = (ctrl_mode_t)s.ctrl.mode;
        sim_scenario_t keep_scen = (sim_scenario_t)s.sim.scenario;
        snapshot_active_mode();
        sim_init(&s.sim, s.base_seed, keep_scen, (uint16_t)pad->knob);
        ctrl_init(&s.ctrl, keep_mode);
        s.time_ms = 0u;
        app_sound(440u, 70u);
        return;
    }

    if (pad->pressed & PAD_A) {
        ctrl_mode_t next = (s.ctrl.mode == MODE_ADAPTIVE) ? MODE_FIXED : MODE_ADAPTIVE;
        app_set_mode(next);
        app_sound(next == MODE_ADAPTIVE ? 980u : 520u, 60u);
    }

    if (pad->pressed & PAD_SEL) {
        sim_add_ped(&s.sim, 1u);
        app_sound(1320u, 40u);
    }

    /* Edge-detect joystick pushes so holding the stick spawns once per push. */
    uint8_t j_ns   = (uint8_t)(pad->y > 40);
    uint8_t j_ew   = (uint8_t)(pad->x > 40);
    uint8_t j_scen = (uint8_t)(pad->y < -40);
    if (j_ns && !s.prev_joy_ns)     { sim_add_veh_ns(&s.sim, 2u); app_sound(700u, 20u); }
    if (j_ew && !s.prev_joy_ew)     { sim_add_veh_ew(&s.sim, 2u); app_sound(760u, 20u); }
    if (j_scen && !s.prev_joy_scen) {
        app_set_scenario((sim_scenario_t)((s.sim.scenario + 1u) % SCEN_COUNT));
        app_sound(600u, 45u);
    }
    s.prev_joy_ns = j_ns;
    s.prev_joy_ew = j_ew;
    s.prev_joy_scen = j_scen;

    if (pad->adc_ok) {
        s.sim.demand_knob = (uint16_t)(pad->knob < 0 ? 0 : pad->knob > 1000 ? 1000 : pad->knob);
    }

    s.time_ms += dt_ms;

    uint8_t prev_phase = s.ctrl.phase;
    ctrl_step(&s.ctrl, &s.sim, dt_ms);
    if (s.ctrl.phase == PH_PED_WALK && prev_phase != PH_PED_WALK) {
        app_sound(1100u, 50u);
    }

    sim_step(&s.sim, dt_ms,
             s.ctrl.phase == PH_NS_GREEN,
             s.ctrl.phase == PH_EW_GREEN,
             s.ctrl.phase == PH_PED_WALK);
}

void app_draw(void)
{
    ui_draw(&s);
}

int app_telemetry(char *body, size_t n)
{
    uint32_t avg_ms = sim_avg_all_wait_ms(&s.sim);
    uint32_t rem_ds = ctrl_remaining_ms(&s.ctrl) / 100u;
    uint32_t fix_ms = (s.ctrl.mode == MODE_FIXED) ? avg_ms : s.last_fixed_wait_ms;
    uint32_t adp_ms = (s.ctrl.mode == MODE_ADAPTIVE) ? avg_ms : s.last_adapt_wait_ms;

    /* TRAF,<ms>,<mode>,<scen>,<phase>,<rem_ds>,<q_ns>,<q_ew>,<q_ped>,<ped_req>,
     *      <avg_wait_ms>,<max_wait_ms>,<served>,<fix_ms>,<adp_ms> */
    return snprintf(body, n,
                    "TRAF,%lu,%u,%u,%u,%lu,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%lu",
                    (unsigned long)s.time_ms,
                    (unsigned)s.ctrl.mode,
                    (unsigned)s.sim.scenario,
                    (unsigned)s.ctrl.phase,
                    (unsigned long)rem_ds,
                    (unsigned)s.sim.q_ns,
                    (unsigned)s.sim.q_ew,
                    (unsigned)s.sim.q_ped,
                    (unsigned)s.sim.ped_req,
                    (unsigned long)avg_ms,
                    (unsigned long)s.sim.max_wait_ms,
                    (unsigned long)(s.sim.served_veh + s.sim.served_ped),
                    (unsigned long)fix_ms,
                    (unsigned long)adp_ms);
}
