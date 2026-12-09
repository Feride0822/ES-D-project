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
    ctrl->walk_at_ms = 0u;
    ctrl->walk_ms = 0u;
}

static int mode_is_valid(ctrl_mode_t mode)
{
    return mode == MODE_FIXED || mode == MODE_ADAPTIVE;
}

/* People waiting for the crossings that open with this green. */
static uint8_t peds_with(const sim_t *sim, int north_south)
{
    uint8_t ns = sim->q_ped_ns < sim->q_ped ? sim->q_ped_ns : sim->q_ped;
    return north_south ? ns : (uint8_t)(sim->q_ped - ns);
}

static uint32_t walk_duration(const ctrl_t *ctrl, uint8_t waiting)
{
    if (ctrl->mode == MODE_FIXED) {
        return CTRL_FIXED_PED_MS;
    }
    uint32_t ms = CTRL_ADAPT_PED_BASE_MS + CTRL_ADAPT_PED_EACH_MS * waiting;
    if (ms < CTRL_ADAPT_PED_MIN_MS) { ms = CTRL_ADAPT_PED_MIN_MS; }
    if (ms > CTRL_ADAPT_PED_MAX_MS) { ms = CTRL_ADAPT_PED_MAX_MS; }
    return ms;
}

/* When this green's walk and flashing clearance are over. */
static uint32_t walk_end(const ctrl_t *ctrl)
{
    return ctrl->walk_ms ?
           ctrl->walk_at_ms + ctrl->walk_ms + CTRL_PED_CLEAR_MS : 0u;
}

static void enter_vehicle_green(ctrl_t *ctrl, const sim_t *sim, int north_south)
{
    uint8_t waiting = peds_with(sim, north_south);

    enter_phase(ctrl, north_south ? PH_NS_GREEN : PH_EW_GREEN,
                ctrl->mode == MODE_FIXED ? CTRL_FIXED_GREEN_MS :
                                           CTRL_ADAPT_MIN_GREEN_MS);
    if (ctrl->mode == MODE_FIXED || waiting > 0u) {
        ctrl->walk_ms = walk_duration(ctrl, waiting);
        if (ctrl->target_ms < walk_end(ctrl)) {
            ctrl->target_ms = walk_end(ctrl);
        }
    } else {
        ctrl->ped_skips++;
    }
}

static int adaptive_should_end_green(ctrl_t *ctrl, const sim_t *sim,
                                     int north_south)
{
    uint8_t active = north_south ? sim->q_ns : sim->q_ew;
    uint8_t other = north_south ? sim->q_ew : sim->q_ns;
    uint32_t other_age = north_south ? sim->age_ew_ms : sim->age_ns_ms;
    uint8_t other_peds = peds_with(sim, !north_south);
    int wanted = other > 0u || other_peds > 0u;

    /* Nobody wants the other road: a late arrival here may start a new walk. */
    uint8_t waiting = peds_with(sim, north_south);
    if (!wanted && waiting > 0u && ctrl->phase_ms >= walk_end(ctrl)) {
        uint32_t walk = walk_duration(ctrl, waiting);
        if (ctrl->phase_ms + walk + CTRL_PED_CLEAR_MS <= CTRL_ADAPT_MAX_GREEN_MS) {
            ctrl->walk_at_ms = ctrl->phase_ms;
            ctrl->walk_ms = walk;
            if (ctrl->target_ms < walk_end(ctrl)) {
                ctrl->target_ms = walk_end(ctrl);
            }
        }
    }

    /* Never turn yellow while people have the walk or are still crossing. */
    if (ctrl->phase_ms < CTRL_ADAPT_MIN_GREEN_MS ||
        ctrl->phase_ms < walk_end(ctrl)) {
        return 0;
    }
    /* Max green ends the green only for someone who wants the other road;
     * otherwise yellow, all-red and green again here is a 3 s stop for
     * nothing.  The green rests here and keeps serving. */
    if (ctrl->phase_ms >= CTRL_ADAPT_MAX_GREEN_MS) {
        if (wanted) {
            return 1;
        }
        ctrl->target_ms = add_ms(ctrl->phase_ms, CTRL_ADAPT_EXTEND_MS);
        return 0;
    }

    /* Gap-out: no car left here and someone is waiting elsewhere. */
    if (wanted && active == 0u) {
        ctrl->gap_outs++;
        return 1;
    }
    /* Under saturation the waiting ages stay past the cap, so without a floor
     * every green is cut to the minimum and time is lost to yellow and
     * all-red.  Cars and people alike cut only a green that has run a while. */
    if (ctrl->phase_ms >= CTRL_ADAPT_STARVE_GREEN_MS &&
        (other_age >= CTRL_ADAPT_STARVE_MS ||
         (other_peds > 0u && sim->age_ped_ms >= CTRL_ADAPT_STARVE_MS))) {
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

void ctrl_emergency(ctrl_t *ctrl, int north_south)
{
    if (ctrl == 0 || ctrl->emergency != 0u) {
        return;                              /* one ambulance at a time */
    }
    ctrl->emergency = north_south ? 1u : 2u;
    ctrl->emergency_ms = 0u;
}

/* A green while an ambulance is on its way or passing.  1 = turn yellow. */
static int emergency_green(ctrl_t *ctrl, int north_south, uint32_t dt_ms)
{
    if (ctrl->emergency == (north_south ? 1u : 2u)) {
        ctrl->emergency_ms = add_ms(ctrl->emergency_ms, dt_ms);
        if (ctrl->emergency_ms >= CTRL_EMERGENCY_HOLD_MS &&
            ctrl->phase_ms >= walk_end(ctrl)) {
            ctrl->emergency = 0u;
        }
        ctrl->target_ms = add_ms(ctrl->phase_ms, ctrl->emergency ?
                          CTRL_EMERGENCY_HOLD_MS - (ctrl->emergency_ms < CTRL_EMERGENCY_HOLD_MS ?
                          ctrl->emergency_ms : CTRL_EMERGENCY_HOLD_MS) : 0u);
        return 0;
    }
    /* The other road is green: end it, but let people finish crossing. */
    if (ctrl_walk(ctrl) == CTRL_WALK_ON) {
        ctrl->walk_ms = ctrl->phase_ms - ctrl->walk_at_ms;
        if (ctrl->walk_ms == 0u) { ctrl->walk_ms = 1u; }
    }
    ctrl->target_ms = walk_end(ctrl);
    return ctrl->phase_ms >= walk_end(ctrl);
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
    ctrl->emergency = 0u;
    ctrl->emergency_ms = 0u;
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
        if (ctrl->emergency) {
            if (emergency_green(ctrl, 1, dt_ms)) {
                enter_phase(ctrl, PH_NS_YELLOW, CTRL_YELLOW_MS);
            }
        } else if (ctrl->mode == MODE_FIXED) {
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
            /* Adaptive stays with N-S only if nobody wants E-W. */
            int back = ctrl->mode == MODE_ADAPTIVE &&
                       sim->q_ew == 0u && peds_with(sim, 0) == 0u &&
                       (sim->q_ns > 0u || peds_with(sim, 1) > 0u);
            if (ctrl->emergency) { back = ctrl->emergency == 1u; }
            enter_vehicle_green(ctrl, sim, back);
        }
        break;

    case PH_EW_GREEN:
        if (ctrl->emergency) {
            if (emergency_green(ctrl, 0, dt_ms)) {
                enter_phase(ctrl, PH_EW_YELLOW, CTRL_YELLOW_MS);
            }
        } else if (ctrl->mode == MODE_FIXED) {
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
            int back = ctrl->mode == MODE_ADAPTIVE &&
                       sim->q_ns == 0u && peds_with(sim, 1) == 0u &&
                       (sim->q_ew > 0u || peds_with(sim, 0) > 0u);
            ctrl->cycles++;
            enter_vehicle_green(ctrl, sim, ctrl->emergency ?
                                ctrl->emergency == 1u : !back);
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

int ctrl_moving(const ctrl_t *ctrl, int north_south)
{
    if (ctrl == 0) {
        return 0;
    }
    ctrl_phase_t green = north_south ? PH_NS_GREEN : PH_EW_GREEN;
    ctrl_phase_t yellow = north_south ? PH_NS_YELLOW : PH_EW_YELLOW;
    return ctrl->phase == green ||
           (ctrl->phase == yellow && ctrl->phase_ms <= CTRL_YELLOW_GO_MS);
}

ctrl_walk_t ctrl_walk(const ctrl_t *ctrl)
{
    if (ctrl == 0 || ctrl->walk_ms == 0u ||
        (ctrl->phase != PH_NS_GREEN && ctrl->phase != PH_EW_GREEN) ||
        ctrl->phase_ms < ctrl->walk_at_ms || ctrl->phase_ms >= walk_end(ctrl)) {
        return CTRL_WALK_OFF;
    }
    return ctrl->phase_ms < ctrl->walk_at_ms + ctrl->walk_ms ?
           CTRL_WALK_ON : CTRL_WALK_CLEAR;
}

uint8_t ctrl_leds(const ctrl_t *ctrl)
{
    if (ctrl == 0) {
        return LED_SAFE_ALL_RED;
    }

    /* One walk LED pair for both directions: it speaks for the crossings
     * beside whichever road is green. */
    uint8_t ped = LED_PED_R;
    if (ctrl_walk(ctrl) == CTRL_WALK_ON) {
        ped = LED_PED_G;
    } else if (ctrl_walk(ctrl) == CTRL_WALK_CLEAR) {
        ped = ((ctrl->phase_ms / 250u) & 1u) ? LED_PED_R : 0u;
    }

    switch ((ctrl_phase_t)ctrl->phase) {
    case PH_NS_GREEN:   return (uint8_t)(LED_NS_G | LED_EW_R | ped);
    case PH_NS_YELLOW:  return LED_NS_Y | LED_EW_R | LED_PED_R;
    case PH_ALL_RED_NS: return LED_NS_R | LED_EW_R | LED_PED_R;
    case PH_EW_GREEN:   return (uint8_t)(LED_NS_R | LED_EW_G | ped);
    case PH_EW_YELLOW:  return LED_NS_R | LED_EW_Y | LED_PED_R;
    case PH_ALL_RED_EW: return LED_NS_R | LED_EW_R | LED_PED_R;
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
