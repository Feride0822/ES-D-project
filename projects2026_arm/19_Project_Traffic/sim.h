/*
 * sim.h - Simulated vehicle & pedestrian demand and wait-time accounting.
 *
 * Pure C (no MCU headers, no RTOS, no floats).  Deterministic given seed,
 * dt_ms, demand knob, scenario, and manual injections.
 */
#ifndef SIM_H
#define SIM_H

#include <stdint.h>

#define SIM_MAX_QUEUE  20u

typedef enum {
    SCEN_BALANCED = 0,   /* equal N-S and E-W vehicle arrivals, light peds */
    SCEN_ASYM_NS  = 1,   /* heavy N-S arterial vs light E-W side street    */
    SCEN_PED_HEAVY = 2,  /* moderate vehicles with frequent pedestrians    */
    SCEN_COUNT
} sim_scenario_t;

typedef struct {
    uint32_t rng;
    uint8_t  scenario;
    uint16_t demand_knob;        /* 0..1000 scaling arrival rates          */

    uint8_t  q_ns, q_ew, q_ped;  /* waiting queues (vehicles / peds)       */
    uint8_t  ped_req;            /* 1 when pedestrian crosswalk requested  */

    uint32_t age_ns_ms;          /* time front N-S vehicle has waited      */
    uint32_t age_ew_ms;          /* time front E-W vehicle has waited      */
    uint32_t age_ped_ms;         /* time front pedestrian has waited       */

    uint32_t arrived_veh;
    uint32_t arrived_ped;
    uint32_t served_veh;
    uint32_t served_ped;

    uint64_t total_veh_wait_ms;
    uint64_t total_ped_wait_ms;
    uint32_t max_wait_ms;

    uint32_t disch_ns_ms;        /* discharge timers while green/walk      */
    uint32_t disch_ew_ms;
    uint32_t disch_ped_ms;
} sim_t;

void     sim_init(sim_t *sim, uint32_t seed, sim_scenario_t scen, uint16_t knob);
void     sim_reset_stats(sim_t *sim, uint32_t seed);
void     sim_set_scenario(sim_t *sim, sim_scenario_t scen);
void     sim_add_veh_ns(sim_t *sim, uint8_t count);
void     sim_add_veh_ew(sim_t *sim, uint8_t count);
void     sim_add_ped(sim_t *sim, uint8_t count);

/* Advance arrival generators, discharge active direction, accumulate waits. */
void     sim_step(sim_t *sim, uint32_t dt_ms,
                  int ns_green, int ew_green, int ped_walk);

uint32_t sim_avg_veh_wait_ms(const sim_t *sim);
uint32_t sim_avg_ped_wait_ms(const sim_t *sim);
uint32_t sim_avg_all_wait_ms(const sim_t *sim);
const char *sim_scenario_name(sim_scenario_t scen);

#endif
