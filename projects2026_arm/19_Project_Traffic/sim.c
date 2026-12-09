/*
 * sim.c - Vehicle & pedestrian traffic simulator (pure integer C).
 */
#include "sim.h"

#define STARTUP_LOST_MS   600u    /* first car moves this long after green    */
#define VEH_DISCHARGE_MS  900u    /* ~1.11 veh/s saturation flow during green */
#define PED_DISCHARGE_MS  450u    /* ~2.22 ped/s crossing flow during walk    */

static uint32_t next_rng(sim_t *sim)
{
    uint32_t x = sim->rng ? sim->rng : 0x1234567u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    sim->rng = x;
    return x;
}

void sim_init(sim_t *sim, uint32_t seed, sim_scenario_t scen, uint16_t knob)
{
    sim->scenario = (uint8_t)(scen < SCEN_COUNT ? scen : SCEN_BALANCED);
    sim->demand_knob = knob > 1000u ? 1000u : knob;
    sim_reset_stats(sim, seed);
}

void sim_reset_stats(sim_t *sim, uint32_t seed)
{
    sim->rng = seed ? seed : 0x9E3779B9u;
    sim->sim_time_ms = 0u;
    sim->q_ns = 2u;
    sim->q_ew = 2u;
    sim->q_ped = 0u;
    sim->ped_req = 0u;
    sim->q_ped_ns = 0u;
    sim->age_ns_ms = sim->age_ew_ms = sim->age_ped_ms = 0u;

    sim->arrived_ns = 2u;
    sim->arrived_ew = 2u;
    sim->arrived_veh = 4u;
    sim->arrived_ped = 0u;

    sim->served_ns = 0u;
    sim->served_ew = 0u;
    sim->served_veh = 0u;
    sim->served_ped = 0u;

    sim->dropped_ns = 0u;
    sim->dropped_ew = 0u;
    sim->dropped_ped = 0u;

    sim->total_ns_wait_ms = 0u;
    sim->total_ew_wait_ms = 0u;
    sim->total_veh_wait_ms = 0u;
    sim->total_ped_wait_ms = 0u;

    sim->max_ns_wait_ms = 0u;
    sim->max_ew_wait_ms = 0u;
    sim->max_ped_wait_ms = 0u;
    sim->max_wait_ms = 0u;

    sim->disch_ns_ms = sim->disch_ew_ms = sim->disch_ped_ms = SIM_STOPPED;
}

void sim_set_scenario(sim_t *sim, sim_scenario_t scen)
{
    if (scen < SCEN_COUNT) {
        sim->scenario = (uint8_t)scen;
    }
}

/* Shared bounded-queue insertion helper (tracks overflow drops). */
static void enqueue(uint8_t *q, uint32_t *arrived, uint32_t *dropped, uint8_t count)
{
    uint32_t space = SIM_MAX_QUEUE - *q;
    uint8_t add = (uint8_t)(count > space ? space : count);
    *q = (uint8_t)(*q + add);
    *arrived += add;
    *dropped += (uint32_t)(count - add);
}

void sim_add_veh_ns(sim_t *sim, uint8_t count)
{
    enqueue(&sim->q_ns, &sim->arrived_ns, &sim->dropped_ns, count);
    sim->arrived_veh = sim->arrived_ns + sim->arrived_ew;
}

void sim_add_veh_ew(sim_t *sim, uint8_t count)
{
    enqueue(&sim->q_ew, &sim->arrived_ew, &sim->dropped_ew, count);
    sim->arrived_veh = sim->arrived_ns + sim->arrived_ew;
}

void sim_add_ped(sim_t *sim, uint8_t count)
{
    /* Newcomers take the two crossing directions in turn (no extra random
     * numbers, so a seed still gives the same arrivals). */
    uint8_t before = sim->q_ped;
    uint32_t turn = sim->arrived_ped & 1u;
    enqueue(&sim->q_ped, &sim->arrived_ped, &sim->dropped_ped, count);
    sim->q_ped_ns = (uint8_t)(sim->q_ped_ns +
                              ((uint32_t)(sim->q_ped - before) + 1u - turn) / 2u);
    if (sim->q_ped > 0u) {
        sim->ped_req = 1u;
    }
}

void sim_get_rates_mhz(const sim_t *sim,
                       uint32_t *ns_mhz, uint32_t *ew_mhz, uint32_t *ped_mhz)
{
    /* Scale factor from knob (0..1000): 30% (quiet) to 170% (rush). */
    uint32_t scale_pct = 30u + ((uint32_t)sim->demand_knob * 140u) / 1000u;
    uint32_t ns = 240u, ew = 240u, ped = 60u;

    if (sim->scenario == SCEN_ASYM_NS) {
        ns = 420u;
        ew = 90u;
        ped = 45u;
    } else if (sim->scenario == SCEN_PED_HEAVY) {
        ns = 220u;
        ew = 220u;
        ped = 220u;
    } else if (sim->scenario == SCEN_RUSH_PEAK) {
        /* 120 s rotating surge: N-S rush -> E-W rush -> Ped + cross-street surge */
        uint32_t slot = (sim->sim_time_ms % SIM_RUSH_CYCLE_MS) / 40000u;
        if (slot == 0u) {
            ns = 460u; ew = 100u; ped = 50u;
        } else if (slot == 1u) {
            ns = 100u; ew = 460u; ped = 50u;
        } else {
            ns = 210u; ew = 210u; ped = 180u;
        }
    }

    *ns_mhz  = (ns  * scale_pct) / 100u;
    *ew_mhz  = (ew  * scale_pct) / 100u;
    *ped_mhz = (ped * scale_pct) / 100u;
}

/* Probability in parts-per-million per dt_ms step:
 * rate_mHz arrivals per 1000 s => rate_mHz * dt_ms / 1,000,000 per step. */
static int roll_arrival(sim_t *sim, uint32_t rate_mHz, uint32_t dt_ms)
{
    uint32_t prob_ppm = rate_mHz * dt_ms;
    uint32_t r = next_rng(sim) % 1000000u;
    return r < prob_ppm;
}

/* *disch_ms counts down to the moment the next one may leave; SIM_STOPPED
 * while the stream has red.  When it goes, the first leaves after the
 * reaction time and the rest one headway apart.  (It used to wait reaction
 * time PLUS a headway - 1.5 s of green with nothing moving - and kept
 * counting while the queue was empty, so later arrivals left 20 ms apart.) */
static void discharge_queue(int active, uint32_t dt_ms,
                            uint32_t startup_ms, uint32_t headway_ms,
                            uint8_t *q, uint32_t *disch_ms,
                            uint32_t *served, uint32_t *age_ms)
{
    if (!active) {
        *disch_ms = SIM_STOPPED;
        return;
    }
    if (*disch_ms == SIM_STOPPED) {
        *disch_ms = startup_ms;
    }
    *disch_ms = *disch_ms > dt_ms ? *disch_ms - dt_ms : 0u;
    if (*q > 0u && *disch_ms == 0u) {
        *disch_ms = headway_ms;
        (*q)--;
        (*served)++;
        if (*q == 0u) {
            *age_ms = 0u;
        } else {
            *age_ms = (*age_ms > headway_ms) ? (*age_ms - headway_ms) : 0u;
        }
    }
}

static void update_wait_age(uint8_t q, uint32_t dt_ms,
                            uint32_t *age_ms, uint32_t *axis_max, uint32_t *global_max)
{
    if (q > 0u) {
        *age_ms += dt_ms;
        if (*age_ms > *axis_max)   { *axis_max = *age_ms; }
        if (*age_ms > *global_max) { *global_max = *age_ms; }
    } else {
        *age_ms = 0u;
    }
}

void sim_step(sim_t *sim, uint32_t dt_ms,
              int ns_green, int ew_green, int ped_walk)
{
    uint32_t ns_mhz, ew_mhz, ped_mhz;
    sim->sim_time_ms += dt_ms;
    sim_get_rates_mhz(sim, &ns_mhz, &ew_mhz, &ped_mhz);

    if (roll_arrival(sim, ns_mhz, dt_ms))  { sim_add_veh_ns(sim, 1u); }
    if (roll_arrival(sim, ew_mhz, dt_ms))  { sim_add_veh_ew(sim, 1u); }
    if (roll_arrival(sim, ped_mhz, dt_ms)) { sim_add_ped(sim, 1u); }

    discharge_queue(ns_green, dt_ms, STARTUP_LOST_MS, VEH_DISCHARGE_MS,
                    &sim->q_ns, &sim->disch_ns_ms, &sim->served_ns, &sim->age_ns_ms);
    discharge_queue(ew_green, dt_ms, STARTUP_LOST_MS, VEH_DISCHARGE_MS,
                    &sim->q_ew, &sim->disch_ew_ms, &sim->served_ew, &sim->age_ew_ms);
    sim->served_veh = sim->served_ns + sim->served_ew;

    /* People: only the direction beside the green road crosses. */
    if (sim->q_ped_ns > sim->q_ped) { sim->q_ped_ns = sim->q_ped; }
    uint8_t other = (uint8_t)(sim->q_ped - sim->q_ped_ns);
    uint8_t group = ns_green ? sim->q_ped_ns : other;
    uint32_t age = sim->age_ped_ms;
    discharge_queue(ped_walk && (ns_green || ew_green), dt_ms,
                    0u, PED_DISCHARGE_MS,
                    &group, &sim->disch_ped_ms, &sim->served_ped, &age);
    if (ns_green) { sim->q_ped_ns = group; } else { other = group; }
    sim->q_ped = (uint8_t)(sim->q_ped_ns + other);
    /* An emptied group must not forget how long the other one has waited. */
    if (group > 0u) { sim->age_ped_ms = age; }
    sim->ped_req = sim->q_ped > 0u;

    /* Accumulate waiting times in 64-bit integrals (Little's Law). */
    uint64_t ns_inc = (uint64_t)sim->q_ns * dt_ms;
    uint64_t ew_inc = (uint64_t)sim->q_ew * dt_ms;
    sim->total_ns_wait_ms  += ns_inc;
    sim->total_ew_wait_ms  += ew_inc;
    sim->total_veh_wait_ms += ns_inc + ew_inc;
    sim->total_ped_wait_ms += (uint64_t)sim->q_ped * dt_ms;

    update_wait_age(sim->q_ns,  dt_ms, &sim->age_ns_ms,  &sim->max_ns_wait_ms,  &sim->max_wait_ms);
    update_wait_age(sim->q_ew,  dt_ms, &sim->age_ew_ms,  &sim->max_ew_wait_ms,  &sim->max_wait_ms);
    update_wait_age(sim->q_ped, dt_ms, &sim->age_ped_ms, &sim->max_ped_wait_ms, &sim->max_wait_ms);
}

uint32_t sim_avg_ns_wait_ms(const sim_t *sim)
{
    return sim->arrived_ns ? (uint32_t)(sim->total_ns_wait_ms / sim->arrived_ns) : 0u;
}

uint32_t sim_avg_ew_wait_ms(const sim_t *sim)
{
    return sim->arrived_ew ? (uint32_t)(sim->total_ew_wait_ms / sim->arrived_ew) : 0u;
}

uint32_t sim_avg_veh_wait_ms(const sim_t *sim)
{
    return sim->arrived_veh ? (uint32_t)(sim->total_veh_wait_ms / sim->arrived_veh) : 0u;
}

uint32_t sim_avg_ped_wait_ms(const sim_t *sim)
{
    return sim->arrived_ped ? (uint32_t)(sim->total_ped_wait_ms / sim->arrived_ped) : 0u;
}

uint32_t sim_avg_all_wait_ms(const sim_t *sim)
{
    uint32_t total_arr = sim->arrived_veh + sim->arrived_ped;
    uint64_t total_wait = sim->total_veh_wait_ms + sim->total_ped_wait_ms;
    return total_arr ? (uint32_t)(total_wait / total_arr) : 0u;
}

const char *sim_scenario_name(sim_scenario_t scen)
{
    switch (scen) {
    case SCEN_BALANCED:  return "BAL";
    case SCEN_ASYM_NS:   return "ASYM";
    case SCEN_PED_HEAVY: return "PED";
    case SCEN_RUSH_PEAK: return "RUSH";
    default:             return "?";
    }
}
