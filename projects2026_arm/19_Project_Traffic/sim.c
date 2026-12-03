/*
 * sim.c - Vehicle & pedestrian traffic simulator (pure integer C).
 */
#include "sim.h"

#define STARTUP_LOST_MS   600u    /* initial reaction lag when green turns on */
#define VEH_DISCHARGE_MS  900u    /* ~1.1 veh/s saturation flow during green  */
#define PED_DISCHARGE_MS  450u    /* ~2.2 ped/s crossing flow during walk     */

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
    sim->q_ns = 2u;
    sim->q_ew = 2u;
    sim->q_ped = 0u;
    sim->ped_req = 0u;
    sim->age_ns_ms = sim->age_ew_ms = sim->age_ped_ms = 0u;
    sim->arrived_veh = 4u;
    sim->arrived_ped = 0u;
    sim->served_veh = 0u;
    sim->served_ped = 0u;
    sim->total_veh_wait_ms = 0u;
    sim->total_ped_wait_ms = 0u;
    sim->max_wait_ms = 0u;
    sim->disch_ns_ms = sim->disch_ew_ms = sim->disch_ped_ms = 0u;
}

void sim_set_scenario(sim_t *sim, sim_scenario_t scen)
{
    if (scen < SCEN_COUNT) {
        sim->scenario = (uint8_t)scen;
    }
}

void sim_add_veh_ns(sim_t *sim, uint8_t count)
{
    uint32_t space = SIM_MAX_QUEUE - sim->q_ns;
    uint8_t add = (uint8_t)(count > space ? space : count);
    sim->q_ns = (uint8_t)(sim->q_ns + add);
    sim->arrived_veh += add;
}

void sim_add_veh_ew(sim_t *sim, uint8_t count)
{
    uint32_t space = SIM_MAX_QUEUE - sim->q_ew;
    uint8_t add = (uint8_t)(count > space ? space : count);
    sim->q_ew = (uint8_t)(sim->q_ew + add);
    sim->arrived_veh += add;
}

void sim_add_ped(sim_t *sim, uint8_t count)
{
    uint32_t space = SIM_MAX_QUEUE - sim->q_ped;
    uint8_t add = (uint8_t)(count > space ? space : count);
    sim->q_ped = (uint8_t)(sim->q_ped + add);
    sim->arrived_ped += add;
    if (sim->q_ped > 0u) {
        sim->ped_req = 1u;
    }
}

/* Probability in parts-per-million per dt_ms step:
 * rate_mHz arrivals per 1000 s => rate_mHz * dt_ms / 1,000,000 per step. */
static int roll_arrival(sim_t *sim, uint32_t rate_mHz, uint32_t dt_ms)
{
    uint32_t prob_ppm = rate_mHz * dt_ms;
    uint32_t r = next_rng(sim) % 1000000u;
    return r < prob_ppm;
}

void sim_step(sim_t *sim, uint32_t dt_ms,
              int ns_green, int ew_green, int ped_walk)
{
    /* Base arrival rates in mHz (arrivals per 1000 s), scaled by knob (0.3x..1.7x). */
    uint32_t scale_pct = 30u + ((uint32_t)sim->demand_knob * 140u) / 1000u;
    uint32_t ns_mhz = 240u, ew_mhz = 240u, ped_mhz = 60u;

    if (sim->scenario == SCEN_ASYM_NS) {
        ns_mhz = 420u;
        ew_mhz = 90u;
        ped_mhz = 45u;
    } else if (sim->scenario == SCEN_PED_HEAVY) {
        ns_mhz = 220u;
        ew_mhz = 220u;
        ped_mhz = 220u;
    }

    ns_mhz  = (ns_mhz  * scale_pct) / 100u;
    ew_mhz  = (ew_mhz  * scale_pct) / 100u;
    ped_mhz = (ped_mhz * scale_pct) / 100u;

    if (roll_arrival(sim, ns_mhz, dt_ms))  { sim_add_veh_ns(sim, 1u); }
    if (roll_arrival(sim, ew_mhz, dt_ms))  { sim_add_veh_ew(sim, 1u); }
    if (roll_arrival(sim, ped_mhz, dt_ms)) { sim_add_ped(sim, 1u); }

    /* Discharge queued vehicles / pedestrians during their green/walk phase. */
    if (ns_green) {
        sim->disch_ns_ms += dt_ms;
        if (sim->q_ns > 0u && sim->disch_ns_ms >= STARTUP_LOST_MS + VEH_DISCHARGE_MS) {
            sim->disch_ns_ms -= VEH_DISCHARGE_MS;
            sim->q_ns--;
            sim->served_veh++;
            sim->age_ns_ms = (sim->q_ns > 0u) ? (sim->age_ns_ms > VEH_DISCHARGE_MS ? sim->age_ns_ms - VEH_DISCHARGE_MS : 0u) : 0u;
        }
    } else {
        sim->disch_ns_ms = 0u;
    }

    if (ew_green) {
        sim->disch_ew_ms += dt_ms;
        if (sim->q_ew > 0u && sim->disch_ew_ms >= STARTUP_LOST_MS + VEH_DISCHARGE_MS) {
            sim->disch_ew_ms -= VEH_DISCHARGE_MS;
            sim->q_ew--;
            sim->served_veh++;
            sim->age_ew_ms = (sim->q_ew > 0u) ? (sim->age_ew_ms > VEH_DISCHARGE_MS ? sim->age_ew_ms - VEH_DISCHARGE_MS : 0u) : 0u;
        }
    } else {
        sim->disch_ew_ms = 0u;
    }

    if (ped_walk) {
        sim->disch_ped_ms += dt_ms;
        sim->ped_req = 0u;
        if (sim->q_ped > 0u && sim->disch_ped_ms >= PED_DISCHARGE_MS) {
            sim->disch_ped_ms -= PED_DISCHARGE_MS;
            sim->q_ped--;
            sim->served_ped++;
            if (sim->q_ped == 0u) { sim->age_ped_ms = 0u; }
        }
    } else {
        sim->disch_ped_ms = 0u;
    }

    /* Accumulate waiting times for everyone currently waiting in queues. */
    sim->total_veh_wait_ms += (uint64_t)(sim->q_ns + sim->q_ew) * dt_ms;
    sim->total_ped_wait_ms += (uint64_t)sim->q_ped * dt_ms;

    if (sim->q_ns > 0u) {
        sim->age_ns_ms += dt_ms;
        if (sim->age_ns_ms > sim->max_wait_ms) { sim->max_wait_ms = sim->age_ns_ms; }
    } else {
        sim->age_ns_ms = 0u;
    }

    if (sim->q_ew > 0u) {
        sim->age_ew_ms += dt_ms;
        if (sim->age_ew_ms > sim->max_wait_ms) { sim->max_wait_ms = sim->age_ew_ms; }
    } else {
        sim->age_ew_ms = 0u;
    }

    if (sim->q_ped > 0u) {
        sim->age_ped_ms += dt_ms;
        if (sim->age_ped_ms > sim->max_wait_ms) { sim->max_wait_ms = sim->age_ped_ms; }
    } else {
        sim->age_ped_ms = 0u;
    }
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
    default:             return "?";
    }
}
