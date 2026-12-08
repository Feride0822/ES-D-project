/*
 * ctrl.c - Demand-responsive signal phases with clearance and safety guards.
 */
#include "ctrl.h"

static uint32_t add_ms(uint32_t value, uint32_t delta)
{
    return UINT32_MAX - value < delta ? UINT32_MAX : value + delta;
}

static void enter_phase(ctrl_t *ctrl, ctrl_phase_t phase, uint32_t duration_ms)
{
    ctrl->phase = (uint8_t)phase;
    ctrl->phase_ms = 0u;
    ctrl->target_ms = duration_ms;
}

static int mode_is_valid(ctrl_mode_t mode)
{
    return mode == MODE_FIXED || mode == MODE_ADAPTIVE;
}

static int ped_due(const sim_t *sim)
{
    if (!sim->ped_req) {
        return 0;
    }

    return sim->q_ped >= 2u ||
           sim->age_ped_ms >= CTRL_ADAPT_PED_WAIT_MS ||
           (sim->q_ns == 0u && sim->q_ew == 0u);
}

static uint32_t ped_duration(const ctrl_t *ctrl, const sim_t *sim)
{
    if (ctrl->mode == MODE_FIXED) {
        return CTRL_FIXED_PED_MS;
    }
    uint32_t ms = CTRL_ADAPT_PED_BASE_MS + CTRL_ADAPT_PED_EACH_MS * sim->q_ped;
    if (ms < CTRL_ADAPT_PED_MIN_MS) { ms = CTRL_ADAPT_PED_MIN_MS; }
    if (ms > CTRL_ADAPT_PED_MAX_MS) { ms = CTRL_ADAPT_PED_MAX_MS; }
    return ms;
}

static void enter_vehicle_green(ctrl_t *ctrl, int north_south)
{
    if (north_south) {
        enter_phase(ctrl, PH_NS_GREEN,
                    ctrl->mode == MODE_FIXED ? CTRL_FIXED_GREEN_MS :
                                                CTRL_ADAPT_MIN_GREEN_MS);
    } else {
        enter_phase(ctrl, PH_EW_GREEN,
                    ctrl->mode == MODE_FIXED ? CTRL_FIXED_GREEN_MS :
                                                CTRL_ADAPT_MIN_GREEN_MS);
    }
}

static int adaptive_should_end_green(ctrl_t *ctrl, const sim_t *sim,
                                     int north_south)
{
    uint8_t active = north_south ? sim->q_ns : sim->q_ew;
    uint8_t other = north_south ? sim->q_ew : sim->q_ns;
    uint32_t other_age = north_south ? sim->age_ew_ms : sim->age_ns_ms;
    int pedestrian_due = ped_due(sim);

    if (ctrl->phase_ms < CTRL_ADAPT_MIN_GREEN_MS) {
        return 0;
    }
    if (ctrl->phase_ms >= CTRL_ADAPT_MAX_GREEN_MS) {
        return 1;
    }

    if (other == 0u && !pedestrian_due) {
        ctrl->target_ms = add_ms(ctrl->phase_ms, CTRL_ADAPT_EXTEND_MS);
        if (ctrl->target_ms > CTRL_ADAPT_MAX_GREEN_MS) {
            ctrl->target_ms = CTRL_ADAPT_MAX_GREEN_MS;
        }
        return 0;
    }

    /* Gap-out: nobody left to serve here and someone is waiting elsewhere.
     * Holding the green for a lone car on the other road only makes it wait. */
    if (active == 0u && (other > 0u || pedestrian_due)) {
        ctrl->gap_outs++;
        return 1;
    }
    /* Under saturation both vehicle ages stay past the cap, so without a floor
     * every green is cut to the minimum and time is lost to yellow and all-red.
     * A starved pedestrian still ends the green at the minimum. */
    if ((ctrl->phase_ms >= CTRL_ADAPT_STARVE_GREEN_MS &&
         other_age >= CTRL_ADAPT_STARVE_MS) ||
        sim->age_ped_ms >= CTRL_ADAPT_STARVE_MS) {
        return 1;
    }
    uint32_t next_target = add_ms(ctrl->phase_ms, CTRL_ADAPT_EXTEND_MS);
    if (next_target > CTRL_ADAPT_MAX_GREEN_MS) {
        next_target = CTRL_ADAPT_MAX_GREEN_MS;
    }
    if (next_target > ctrl->target_ms) {
        ctrl->target_ms = next_target;
    }
    return 0;
}

void ctrl_init(ctrl_t *ctrl, ctrl_mode_t mode)
{
    if (ctrl == 0) {
        return;
    }

    ctrl->mode = (uint8_t)(mode_is_valid(mode) ? mode : MODE_ADAPTIVE);
    ctrl->cycles = 0u;
    ctrl->ped_skips = 0u;
    ctrl->gap_outs = 0u;
    enter_phase(ctrl, PH_ALL_RED_EW, CTRL_ALL_RED_MS);
}

void ctrl_set_mode(ctrl_t *ctrl, ctrl_mode_t mode)
{
    if (ctrl == 0 || !mode_is_valid(mode)) {
        return;
    }
    ctrl_init(ctrl, mode);
}

void ctrl_step(ctrl_t *ctrl, sim_t *sim, uint32_t dt_ms)
{
    if (ctrl == 0 || sim == 0) {
        return;
    }
    if (ctrl->phase >= PH_COUNT || !mode_is_valid((ctrl_mode_t)ctrl->mode)) {
        ctrl_init(ctrl, MODE_ADAPTIVE);
        return;
    }

    ctrl->phase_ms = add_ms(ctrl->phase_ms, dt_ms);

    switch ((ctrl_phase_t)ctrl->phase) {
    case PH_NS_GREEN:
        if (ctrl->mode == MODE_FIXED) {
            if (ctrl->phase_ms >= CTRL_FIXED_GREEN_MS) {
                enter_phase(ctrl, PH_NS_YELLOW, CTRL_YELLOW_MS);
            }
        } else if (adaptive_should_end_green(ctrl, sim, 1)) {
            enter_phase(ctrl, PH_NS_YELLOW, CTRL_YELLOW_MS);
        }
        break;

    case PH_NS_YELLOW:
        if (ctrl->phase_ms >= CTRL_YELLOW_MS) {
            enter_phase(ctrl, PH_ALL_RED_NS, CTRL_ALL_RED_MS);
        }
        break;

    case PH_ALL_RED_NS:
        if (ctrl->phase_ms >= CTRL_ALL_RED_MS) {
            if (ctrl->mode == MODE_FIXED) {
                enter_vehicle_green(ctrl, 0);
            } else if (ped_due(sim)) {
                /* Pedestrians may cross after either road's green, so a
                 * due request waits half a cycle at most, not a whole one. */
                enter_phase(ctrl, PH_PED_WALK, ped_duration(ctrl, sim));
            } else if (sim->q_ew > 0u) {
                enter_vehicle_green(ctrl, 0);
            } else if (sim->ped_req) {
                enter_phase(ctrl, PH_PED_WALK, ped_duration(ctrl, sim));
            } else if (sim->q_ns > 0u) {
                enter_vehicle_green(ctrl, 1);
            } else {
                enter_vehicle_green(ctrl, 0);
            }
        }
        break;

    case PH_EW_GREEN:
        if (ctrl->mode == MODE_FIXED) {
            if (ctrl->phase_ms >= CTRL_FIXED_GREEN_MS) {
                enter_phase(ctrl, PH_EW_YELLOW, CTRL_YELLOW_MS);
            }
        } else if (adaptive_should_end_green(ctrl, sim, 0)) {
            enter_phase(ctrl, PH_EW_YELLOW, CTRL_YELLOW_MS);
        }
        break;

    case PH_EW_YELLOW:
        if (ctrl->phase_ms >= CTRL_YELLOW_MS) {
            enter_phase(ctrl, PH_ALL_RED_EW, CTRL_ALL_RED_MS);
        }
        break;

    case PH_ALL_RED_EW:
        if (ctrl->phase_ms >= CTRL_ALL_RED_MS) {
            ctrl->cycles++;
            if (ctrl->mode == MODE_FIXED) {
                enter_phase(ctrl, PH_PED_WALK, CTRL_FIXED_PED_MS);
            } else if (ped_due(sim)) {
                ctrl->cycles++;
                enter_phase(ctrl, PH_PED_WALK, ped_duration(ctrl, sim));
            } else {
                ctrl->ped_skips++;
                if (sim->q_ns > 0u || sim->q_ew == 0u) {
                    enter_vehicle_green(ctrl, 1);
                } else {
                    enter_vehicle_green(ctrl, 0);
                }
            }
        }
        break;

    case PH_PED_WALK:
        if (ctrl->phase_ms >= ctrl->target_ms) {
            enter_phase(ctrl, PH_PED_CLEAR, CTRL_PED_CLEAR_MS);
        }
        break;

    case PH_PED_CLEAR:
        if (ctrl->phase_ms >= CTRL_PED_CLEAR_MS) {
            if (ctrl->mode == MODE_ADAPTIVE &&
                sim->q_ew > sim->q_ns && sim->q_ew > 0u) {
                enter_vehicle_green(ctrl, 0);
            } else {
                enter_vehicle_green(ctrl, 1);
            }
        }
        break;

    case PH_COUNT:
    default:
        ctrl_init(ctrl, MODE_ADAPTIVE);
        break;
    }
}

uint32_t ctrl_remaining_ms(const ctrl_t *ctrl)
{
    if (ctrl == 0 || ctrl->target_ms <= ctrl->phase_ms) {
        return 0u;
    }
    return ctrl->target_ms - ctrl->phase_ms;
}

uint8_t ctrl_leds(const ctrl_t *ctrl)
{
    if (ctrl == 0) {
        return LED_SAFE_ALL_RED;
    }

    switch ((ctrl_phase_t)ctrl->phase) {
    case PH_NS_GREEN:   return LED_NS_G | LED_EW_R | LED_PED_R;
    case PH_NS_YELLOW:  return LED_NS_Y | LED_EW_R | LED_PED_R;
    case PH_ALL_RED_NS: return LED_NS_R | LED_EW_R | LED_PED_R;
    case PH_EW_GREEN:   return LED_NS_R | LED_EW_G | LED_PED_R;
    case PH_EW_YELLOW:  return LED_NS_R | LED_EW_Y | LED_PED_R;
    case PH_ALL_RED_EW: return LED_NS_R | LED_EW_R | LED_PED_R;
    case PH_PED_WALK:   return LED_NS_R | LED_EW_R | LED_PED_G;
    case PH_PED_CLEAR:
        return (uint8_t)(LED_NS_R | LED_EW_R |
                         (((ctrl->phase_ms / 250u) & 1u) ? LED_PED_R : 0u));
    case PH_COUNT:
    default:
        return LED_SAFE_ALL_RED;
    }
}

const char *ctrl_phase_name(ctrl_phase_t phase)
{
    switch (phase) {
    case PH_NS_GREEN:   return "NS-G";
    case PH_NS_YELLOW:  return "NS-Y";
    case PH_ALL_RED_NS:
    case PH_ALL_RED_EW: return "ALLR";
    case PH_EW_GREEN:   return "EW-G";
    case PH_EW_YELLOW:  return "EW-Y";
    case PH_PED_WALK:   return "WALK";
    case PH_PED_CLEAR:  return "CLR";
    case PH_COUNT:
    default:            return "SAFE";
    }
}

const char *ctrl_mode_name(ctrl_mode_t mode)
{
    switch (mode) {
    case MODE_FIXED:    return "FIXED";
    case MODE_ADAPTIVE: return "ADAPT";
    default:            return "INVALID";
    }
}
