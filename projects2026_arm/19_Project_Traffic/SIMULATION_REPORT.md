# Simulation Methodology & Demand Analysis (Member 1)

This document provides the simulation methodology, arrival/discharge tables, fairness analysis, and 64-bit accumulator verification for **Lab 19 Final Report (Section B4)**.

---

## 1. Arrival & Demand Model (`sim.c`)

- **Deterministic PRNG:** 32-bit `xorshift32` (`next_rng()`) seeded from `app_init(seed)` so identical seeds and inputs replay identically on STM32C031C6 and PC host tests.
- **Bernoulli-per-step Poisson approximation:** At step `dt_ms` (20 ms = 50 Hz), an arrival rate of `rate_mHz` (arrivals per 1,000 s) corresponds to per-step probability:
  `prob_ppm = rate_mHz * dt_ms` (out of `1,000,000`).
- **Demand knob scaling (`demand_knob` ∈ [0, 1000]):**
  `scale_pct = 30 + (demand_knob * 140) / 1000` (0.30× at knob `0`, 1.00× at knob `500`, 1.70× at knob `1000`).

### Base Arrival Rates (`knob = 500`, `scale_pct = 100%`)

| Scenario | ID | N-S Rate (mHz) | E-W Rate (mHz) | Ped Rate (mHz) | Profile |
|---|---|---|---|---|---|
| `SCEN_BALANCED` | `BAL` | 240 (0.24 veh/s) | 240 (0.24 veh/s) | 60 (0.06 ped/s) | Symmetric arterial traffic, light pedestrian crossings |
| `SCEN_ASYM_NS` | `ASYM` | 420 (0.42 veh/s) | 90 (0.09 veh/s) | 45 (0.045 ped/s) | Heavy N-S main road vs. quiet E-W side street |
| `SCEN_PED_HEAVY` | `PED` | 220 (0.22 veh/s) | 220 (0.22 veh/s) | 220 (0.22 ped/s) | Balanced vehicles with frequent pedestrian crosswalk demand |
| `SCEN_RUSH_PEAK` | `RUSH` | 460 / 100 / 210 | 100 / 460 / 210 | 50 / 50 / 180 | 120 s rotating surge (0–40 s N-S, 40–80 s E-W, 80–120 s Ped+Cross) |

**1-Hour Empirical Validation (`SCEN_ASYM_NS`, `knob = 500`, `seed = 123`):**
- Expected arrivals in 3,600 s: N-S ≈ 1,512, E-W ≈ 324, Ped ≈ 162.
- Measured (`host/test_app.c` [9]): **N-S = 1,466**, **E-W = 309**, **Ped = 174** (all within expected Poisson variance; per-axis invariants `arrived_ns + arrived_ew == arrived_veh` and `served_ns + served_ew == served_veh` hold).

---

## 2. Queueing, Saturation Flow & Overflow Handling

- **Bounded queue capacity:** `SIM_MAX_QUEUE = 20` per approach (`q_ns`, `q_ew`, `q_ped`). When an arrival or manual spawn exceeds available space, `enqueue()` clamps to `SIM_MAX_QUEUE` and records lost demand in `dropped_ns`, `dropped_ew`, and `dropped_ped`.
- **Vehicle discharge (`ns_green` / `ew_green`):** `STARTUP_LOST_MS = 600 ms` initial startup reaction lag per green phase, followed by `VEH_DISCHARGE_MS = 900 ms` headway (~1.11 veh/s saturation flow).
- **Pedestrian discharge (`ped_walk`):** `0 ms` startup lag, `PED_DISCHARGE_MS = 450 ms` headway (~2.22 ped/s crossing flow); `ped_req` latches when `q_ped > 0` and clears on entering `PH_PED_WALK`.

---

## 3. Wait-Time Accounting & 64-Bit Overflow Safety

- **Little's-Law integral accumulators:** Every `dt_ms` step adds `(uint64_t)q_axis * dt_ms` to `total_ns_wait_ms`, `total_ew_wait_ms`, and `total_ped_wait_ms` (`total_veh_wait_ms = total_ns_wait_ms + total_ew_wait_ms`).
- **Per-axis mean wait time:** `sim_avg_ns_wait_ms()`, `sim_avg_ew_wait_ms()`, `sim_avg_ped_wait_ms()` divide the 64-bit wait integral by total arrived entities (`arrived_axis`) so unserved queued traffic cannot under-report waiting time.
- **Head-of-queue age (`age_ns_ms`, `age_ew_ms`, `age_ped_ms`):** Incremented every step while `q > 0` and decremented by headway on discharge (zeroed when `q == 0`), updating `max_ns_wait_ms`, `max_ew_wait_ms`, `max_ped_wait_ms`, and `max_wait_ms`.
- **64-bit overflow analysis:** At continuous maximum saturation (`SIM_MAX_QUEUE = 20` per axis), each axis accumulates `20,000 ms` per simulated second. `UINT64_MAX` (`1.84467 × 10^19 ms`) would require over `2.9 × 10^7` years to wrap. Host test [9] explicitly verifies accumulation past `UINT32_MAX` (`5,000,000,000 ms`) with zero wraparound.

---

## 4. Measured Fixed vs. Adaptive Fairness & Wait-Time Results

Measured with `host/run.sh` (`seed = 2026`, `knob = 500`, `600,000 ms` = 10 simulated minutes per run, one seed; the multi-seed sweep is in `FINAL_REPORT.md`):

| Scenario | Mode | Overall Avg (ms) | N-S Avg (ms) | E-W Avg (ms) | Ped Avg (ms) | Max Wait (ms) | Served | Wait Reduction |
|---|---|---|---|---|---|---|---|---|
| **BALANCED** | Fixed | 12,816 | 14,248 | 12,037 | 9,912 | 117,180 | 306 | — |
| **BALANCED** | Adaptive | **8,128** | 8,084 | 7,782 | 9,759 | 25,060 | 311 | **36%** |
| **ASYM N-S** | Fixed | 34,664 | 43,946 | 10,775 | 10,413 | 428,060 | 257 | — |
| **ASYM N-S** | Adaptive | **8,051** | 7,278 | 9,293 | 13,020 | 22,940 | 298 | **76%** |
| **PED-HEAVY** | Fixed | 12,752 | 13,095 | 11,893 | 13,237 | 69,180 | 375 | — |
| **PED-HEAVY** | Adaptive | **8,951** | 10,546 | 8,443 | 7,927 | 35,740 | 377 | **29%** |
| **RUSH-PEAK** | Fixed | 17,260 | 17,089 | 19,242 | 10,956 | 94,940 | 348 | — |
| **RUSH-PEAK** | Adaptive | **7,781** | 7,916 | 7,144 | 9,569 | 38,120 | 350 | **54%** |

**Fairness observations:**
- In **ASYM N-S**, Fixed timing severely starves the main N-S arterial (`43,946 ms` avg, `428,060 ms` max wait) because it allocates equal 10 s greens and mandatory 5 s ped phases; Adaptive drops N-S wait by 83% while keeping E-W (`9,293 ms`) and Ped (`13,020 ms`) well below the 18 s starvation ceiling.
- In **RUSH-PEAK**, Adaptive equalizes waiting times across all three road users (`7,916 ms` N-S, `7,144 ms` E-W, `9,569 ms` Ped) despite 40 s rotating directional surges, cutting overall wait time by **54%**.
