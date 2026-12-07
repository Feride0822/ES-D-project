#ifndef TRAFFIC_TEST_SIM_H
#define TRAFFIC_TEST_SIM_H

#include <stdint.h>

#define SIM_MAX_QUEUE 20u

typedef enum {
    SCEN_BALANCED = 0,
    SCEN_ASYM_NS,
    SCEN_PED_HEAVY,
    SCEN_RUSH_PEAK,
    SCEN_COUNT
} sim_scenario_t;

typedef struct {
    uint32_t rng;
    uint32_t sim_time_ms;
    uint8_t scenario;
    uint16_t demand_knob;
    uint8_t q_ns, q_ew, q_ped, ped_req;
    uint32_t age_ns_ms, age_ew_ms, age_ped_ms;
    uint32_t max_wait_ms, served_veh, served_ped;
} sim_t;

void sim_init(sim_t *sim, uint32_t seed, sim_scenario_t scenario, uint16_t knob);
void sim_reset_stats(sim_t *sim, uint32_t seed);
void sim_set_scenario(sim_t *sim, sim_scenario_t scenario);
void sim_add_veh_ns(sim_t *sim, uint8_t count);
void sim_add_veh_ew(sim_t *sim, uint8_t count);
void sim_add_ped(sim_t *sim, uint8_t count);
void sim_step(sim_t *sim, uint32_t dt_ms, int ns_green, int ew_green, int ped_walk);
uint32_t sim_avg_all_wait_ms(const sim_t *sim);
const char *sim_scenario_name(sim_scenario_t scenario);

#endif
