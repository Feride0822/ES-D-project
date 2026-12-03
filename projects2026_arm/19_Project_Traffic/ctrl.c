/*
 * ctrl.c - Fixed-time vs Adaptive demand-responsive signal controller.
 */
#include "ctrl.h"

static void enter_phase(ctrl_t *c, ctrl_phase_t ph, uint32_t target_ms)
{
    c->phase = (uint8_t)ph;
    c->phase_ms = 0u;
    c->target_ms = target_ms;
}

void ctrl_init(ctrl_t *c, ctrl_mode_t mode)
{
    c->mode = (uint8_t)(mode == MODE_FIXED ? MODE_FIXED : MODE_ADAPTIVE);
    c->cycles = 0u;
    c->ped_skips = 0u;
    c->gap_outs = 0u;
    /* Start in safe All-Red clearance before opening N-S Green. */
    enter_phase(c, PH_ALL_RED_EW, CTRL_ALL_RED_MS);
}

void ctrl_set_mode(ctrl_t *c, ctrl_mode_t mode)
{
    ctrl_init(c, mode);
}

static uint32_t green_target_for_init(const ctrl_t *c)
{
    return (c->mode == MODE_FIXED) ? CTRL_FIXED_GREEN_MS : CTRL_ADAPT_MIN_GREEN_MS;
}

static uint32_t ped_walk_duration(const ctrl_t *c, const sim_t *sim)
{
    if (c->mode == MODE_FIXED) { return CTRL_FIXED_PED_MS; }
    return (sim->q_ped > 3u) ? 5000u : 3000u;
}

static int ped_should_serve(const sim_t *sim)
{
    if (!sim->ped_req) { return 0; }
    return (sim->q_ped >= 2u || sim->age_ped_ms >= 8000u ||
            (sim->q_ns == 0u && sim->q_ew == 0u));
}

static int adaptive_should_end_green(ctrl_t *c, const sim_t *sim, int is_ns)
{
    if (c->phase_ms < CTRL_ADAPT_MIN_GREEN_MS) {
        return 0;
    }
    if (c->phase_ms >= CTRL_ADAPT_MAX_GREEN_MS) {
        return 1;
    }

    uint8_t  active_q  = is_ns ? sim->q_ns : sim->q_ew;
    uint8_t  other_q   = is_ns ? sim->q_ew : sim->q_ns;
    uint32_t other_age = is_ns ? sim->age_ew_ms : sim->age_ns_ms;
    int      ped_due   = ped_should_serve(sim);

    /* If nobody is waiting elsewhere, hold green without wasting clearance time. */
    if (other_q == 0u && !ped_due) {
        c->target_ms = c->phase_ms + CTRL_ADAPT_EXTEND_MS;
        return 0;
    }

    /* Gap-out: active approach emptied and opposing demand warrants switching. */
    if (active_q == 0u && (other_q >= 2u || other_age >= 6000u || ped_due)) {
        c->gap_outs++;
        return 1;
    }
    /* Anti-starvation: opposing direction or pedestrian has waited too long. */
    if (other_age >= CTRL_ADAPT_STARVE_MS || sim->age_ped_ms >= CTRL_ADAPT_STARVE_MS) {
        return 1;
    }
    /* Demand balance: opposing queue is substantially larger after 8 s. */
    if (c->phase_ms >= 8000u && other_q >= (uint8_t)(active_q + 4u)) {
        return 1;
    }

    /* Extend planned window smoothly while demand continues. */
    uint32_t next_t = c->phase_ms + CTRL_ADAPT_EXTEND_MS;
    if (next_t > CTRL_ADAPT_MAX_GREEN_MS) { next_t = CTRL_ADAPT_MAX_GREEN_MS; }
    if (next_t > c->target_ms) { c->target_ms = next_t; }
    return 0;
}

void ctrl_step(ctrl_t *c, sim_t *sim, uint32_t dt_ms)
{
    c->phase_ms += dt_ms;

    switch ((ctrl_phase_t)c->phase) {
    case PH_NS_GREEN:
        if (c->mode == MODE_FIXED) {
            if (c->phase_ms >= CTRL_FIXED_GREEN_MS) {
                enter_phase(c, PH_NS_YELLOW, CTRL_YELLOW_MS);
            }
        } else if (adaptive_should_end_green(c, sim, 1)) {
            enter_phase(c, PH_NS_YELLOW, CTRL_YELLOW_MS);
        }
        break;

    case PH_NS_YELLOW:
        if (c->phase_ms >= CTRL_YELLOW_MS) {
            enter_phase(c, PH_ALL_RED_NS, CTRL_ALL_RED_MS);
        }
        break;

    case PH_ALL_RED_NS:
        if (c->phase_ms >= CTRL_ALL_RED_MS) {
            if (c->mode == MODE_FIXED) {
                enter_phase(c, PH_EW_GREEN, green_target_for_init(c));
            } else if (sim->q_ew > 0u) {
                enter_phase(c, PH_EW_GREEN, green_target_for_init(c));
            } else if (sim->ped_req) {
                enter_phase(c, PH_PED_WALK, ped_walk_duration(c, sim));
            } else if (sim->q_ns > 0u) {
                enter_phase(c, PH_NS_GREEN, green_target_for_init(c));
            } else {
                enter_phase(c, PH_EW_GREEN, green_target_for_init(c));
            }
        }
        break;

    case PH_EW_GREEN:
        if (c->mode == MODE_FIXED) {
            if (c->phase_ms >= CTRL_FIXED_GREEN_MS) {
                enter_phase(c, PH_EW_YELLOW, CTRL_YELLOW_MS);
            }
        } else if (adaptive_should_end_green(c, sim, 0)) {
            enter_phase(c, PH_EW_YELLOW, CTRL_YELLOW_MS);
        }
        break;

    case PH_EW_YELLOW:
        if (c->phase_ms >= CTRL_YELLOW_MS) {
            enter_phase(c, PH_ALL_RED_EW, CTRL_ALL_RED_MS);
        }
        break;

    case PH_ALL_RED_EW:
        if (c->phase_ms >= CTRL_ALL_RED_MS) {
            c->cycles++;
            if (c->mode == MODE_FIXED) {
                enter_phase(c, PH_PED_WALK, ped_walk_duration(c, sim));
            } else if (ped_should_serve(sim)) {
                enter_phase(c, PH_PED_WALK, ped_walk_duration(c, sim));
            } else {
                c->ped_skips++;
                if (sim->q_ns > 0u || sim->q_ew == 0u) {
                    enter_phase(c, PH_NS_GREEN, green_target_for_init(c));
                } else {
                    enter_phase(c, PH_EW_GREEN, green_target_for_init(c));
                }
            }
        }
        break;

    case PH_PED_WALK:
        if (c->phase_ms >= c->target_ms) {
            enter_phase(c, PH_PED_CLEAR, CTRL_PED_CLEAR_MS);
        }
        break;

    case PH_PED_CLEAR:
        if (c->phase_ms >= CTRL_PED_CLEAR_MS) {
            if (c->mode == MODE_ADAPTIVE && sim->q_ew > sim->q_ns && sim->q_ew > 0u) {
                enter_phase(c, PH_EW_GREEN, green_target_for_init(c));
            } else {
                enter_phase(c, PH_NS_GREEN, green_target_for_init(c));
            }
        }
        break;

    default:
        enter_phase(c, PH_ALL_RED_EW, CTRL_ALL_RED_MS);
        break;
    }
}

uint32_t ctrl_remaining_ms(const ctrl_t *c)
{
    return (c->target_ms > c->phase_ms) ? (c->target_ms - c->phase_ms) : 0u;
}

/* Safety-by-construction LED mapping: conflicting greens/yellows cannot
 * simultaneously light.  During PH_PED_CLEAR, Ped Red blinks at 2 Hz. */
uint8_t ctrl_leds(const ctrl_t *c)
{
    switch ((ctrl_phase_t)c->phase) {
    case PH_NS_GREEN:   return LED_NS_G | LED_EW_R | LED_PED_R;
    case PH_NS_YELLOW:  return LED_NS_Y | LED_EW_R | LED_PED_R;
    case PH_ALL_RED_NS: return LED_NS_R | LED_EW_R | LED_PED_R;
    case PH_EW_GREEN:   return LED_NS_R | LED_EW_G | LED_PED_R;
    case PH_EW_YELLOW:  return LED_NS_R | LED_EW_Y | LED_PED_R;
    case PH_ALL_RED_EW: return LED_NS_R | LED_EW_R | LED_PED_R;
    case PH_PED_WALK:   return LED_NS_R | LED_EW_R | LED_PED_G;
    case PH_PED_CLEAR:
        return (uint8_t)(LED_NS_R | LED_EW_R |
                         (((c->phase_ms / 250u) & 1u) ? LED_PED_R : 0u));
    default:            return LED_SAFE_ALL_RED;
    }
}

const char *ctrl_phase_name(ctrl_phase_t ph)
{
    switch (ph) {
    case PH_NS_GREEN:   return "NS-G";
    case PH_NS_YELLOW:  return "NS-Y";
    case PH_ALL_RED_NS: return "ALLR";
    case PH_EW_GREEN:   return "EW-G";
    case PH_EW_YELLOW:  return "EW-Y";
    case PH_ALL_RED_EW: return "ALLR";
    case PH_PED_WALK:   return "WALK";
    case PH_PED_CLEAR:  return "CLR ";
    default:            return "SAFE";
    }
}

const char *ctrl_mode_name(ctrl_mode_t mode)
{
    return (mode == MODE_FIXED) ? "FIXED" : "ADAPT";
}
