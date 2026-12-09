/*
 * sim.h - Simulated vehicle & pedestrian demand and wait-time accounting.
 *
 * Pure C (no MCU headers, no RTOS, no floats).  Deterministic given seed,
 * dt_ms, demand knob, scenario, and manual injections.
 */
#ifndef SIM_H
#define SIM_H

#include <stdint.h>

#define SIM_MAX_QUEUE     20u
#define SIM_STOPPED       0xFFFFFFFFu  /* disch_*_ms of a stream with red   */
#define SIM_RUSH_CYCLE_MS 120000u  /* 2-minute repeating rush-hour cycle */

typedef enum {
    SCEN_BALANCED  = 0,  /* equal N-S and E-W vehicle arrivals, light peds */
    SCEN_ASYM_NS   = 1,  /* heavy N-S arterial vs light E-W side street    */
    SCEN_PED_HEAVY = 2,  /* moderate vehicles with frequent pedestrians    */
    SCEN_RUSH_PEAK = 3,  /* time-varying surge rotating N-S, E-W, and Ped  */
    SCEN_COUNT
} sim_scenario_t;

typedef struct {
    uint32_t rng;
    uint32_t sim_time_ms;        /* elapsed simulation time (for RUSH)     */
    uint8_t  scenario;
    uint16_t demand_knob;        /* 0..1000 scaling arrival rates          */

    uint8_t  q_ns, q_ew, q_ped;  /* waiting queues (vehicles / peds)       */
    uint8_t  ped_req;            /* 1 while anyone waits to cross          */
    uint8_t  q_ped_ns;           /* of q_ped, those who walk with N-S green
                                    (the rest walk with E-W green)         */

    uint32_t age_ns_ms;          /* time front N-S vehicle has waited      */
    uint32_t age_ew_ms;          /* time front E-W vehicle has waited      */
    uint32_t age_ped_ms;         /* time front pedestrian has waited       */

    uint32_t arrived_ns;         /* per-axis arrival counts                */
    uint32_t arrived_ew;
    uint32_t arrived_veh;        /* invariant: arrived_ns + arrived_ew     */
    uint32_t arrived_ped;

    uint32_t served_ns;          /* per-axis served counts                 */
    uint32_t served_ew;
    uint32_t served_veh;         /* invariant: served_ns + served_ew       */
    uint32_t served_ped;

    uint32_t dropped_ns;         /* arrivals dropped when queue == MAX     */
    uint32_t dropped_ew;
    uint32_t dropped_ped;

    uint64_t total_ns_wait_ms;   /* 64-bit wait-time integrals (never wrap)*/
    uint64_t total_ew_wait_ms;
    uint64_t total_veh_wait_ms;  /* invariant: total_ns + total_ew         */
    uint64_t total_ped_wait_ms;

    uint32_t max_ns_wait_ms;
    uint32_t max_ew_wait_ms;
    uint32_t max_ped_wait_ms;
    uint32_t max_wait_ms;        /* overall max across all three axes      */

    uint32_t disch_ns_ms;        /* ms until the next may leave, or       */
                                 /* SIM_STOPPED while the stream has red  */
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

/* Query active arrival rates (mHz = arrivals per 1000 s) after knob scaling. */
void     sim_get_rates_mhz(const sim_t *sim,
                           uint32_t *ns_mhz, uint32_t *ew_mhz, uint32_t *ped_mhz);

uint32_t sim_avg_ns_wait_ms(const sim_t *sim);
uint32_t sim_avg_ew_wait_ms(const sim_t *sim);
uint32_t sim_avg_veh_wait_ms(const sim_t *sim);
uint32_t sim_avg_ped_wait_ms(const sim_t *sim);
uint32_t sim_avg_all_wait_ms(const sim_t *sim);
const char *sim_scenario_name(sim_scenario_t scen);

#endif
