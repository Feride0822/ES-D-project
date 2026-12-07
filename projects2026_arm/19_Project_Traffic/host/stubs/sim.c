#include "sim.h"

#include <string.h>

static void enqueue(uint8_t *queue, uint8_t count)
{
    uint8_t space = (uint8_t)(SIM_MAX_QUEUE - *queue);
    *queue = (uint8_t)(*queue + (count > space ? space : count));
}

void sim_init(sim_t *sim, uint32_t seed, sim_scenario_t scenario, uint16_t knob)
{
    memset(sim, 0, sizeof *sim);
    sim->rng = seed;
    sim->scenario = (uint8_t)(scenario < SCEN_COUNT ? scenario : SCEN_BALANCED);
    sim->demand_knob = knob > 1000u ? 1000u : knob;
    sim->q_ns = 2u;
    sim->q_ew = 2u;
}

void sim_reset_stats(sim_t *sim, uint32_t seed)
{
    sim_scenario_t scenario = (sim_scenario_t)sim->scenario;
    uint16_t knob = sim->demand_knob;
    sim_init(sim, seed, scenario, knob);
}

void sim_set_scenario(sim_t *sim, sim_scenario_t scenario)
{
    if (scenario < SCEN_COUNT) {
        sim->scenario = (uint8_t)scenario;
    }
}

void sim_add_veh_ns(sim_t *sim, uint8_t count)
{
    enqueue(&sim->q_ns, count);
}

void sim_add_veh_ew(sim_t *sim, uint8_t count)
{
    enqueue(&sim->q_ew, count);
}

void sim_add_ped(sim_t *sim, uint8_t count)
{
    enqueue(&sim->q_ped, count);
    if (sim->q_ped > 0u) {
        sim->ped_req = 1u;
    }
}

void sim_step(sim_t *sim, uint32_t dt_ms, int ns_green, int ew_green, int ped_walk)
{
    sim->sim_time_ms += dt_ms;
    if (ns_green && sim->q_ns > 0u) {
        sim->age_ns_ms = 0u;
    } else if (sim->q_ns > 0u) {
        sim->age_ns_ms += dt_ms;
    }
    if (ew_green && sim->q_ew > 0u) {
        sim->age_ew_ms = 0u;
    } else if (sim->q_ew > 0u) {
        sim->age_ew_ms += dt_ms;
    }
    if (ped_walk) {
        sim->ped_req = 0u;
        if (sim->q_ped > 0u) {
            sim->q_ped--;
            sim->served_ped++;
        }
    } else if (sim->q_ped > 0u) {
        sim->age_ped_ms += dt_ms;
    }
    if (ns_green && sim->q_ns > 0u) {
        sim->q_ns--;
        sim->served_veh++;
    }
    if (ew_green && sim->q_ew > 0u) {
        sim->q_ew--;
        sim->served_veh++;
    }
}

uint32_t sim_avg_all_wait_ms(const sim_t *sim)
{
    return sim->sim_time_ms;
}

const char *sim_scenario_name(sim_scenario_t scenario)
{
    switch (scenario) {
    case SCEN_BALANCED:  return "BAL";
    case SCEN_ASYM_NS:   return "ASYM";
    case SCEN_PED_HEAVY: return "PED";
    case SCEN_RUSH_PEAK: return "RUSH";
    default:             return "?";
    }
}
