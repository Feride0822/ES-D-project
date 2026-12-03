# Project Proposal — Adaptive Traffic Intersection

```
TITLE:              Adaptive Traffic Intersection        TRACK: D (Own Idea)
TEAM:               4 members (see TEAM_TASKS.md)

ONE SENTENCE:       It adjusts N-S, E-W, and pedestrian traffic-light timing to
                    simulated queue demand so that average waiting time drops
                    compared with a fixed-cycle controller while preserving
                    signal safety invariants.

MVP (<= 3 lines, end to end, demo week 4):
  1. 8-LED + OLED 4-way intersection FSM with Fixed and Adaptive modes toggled
     live by Button A and driven by a deterministic demand simulator.
  2. Host benchmark comparing Fixed vs Adaptive wait times over 10-min runs.
  3. RTOS health/watchdog coverage across all 5 periodic tasks including LEDs.

TARGET (what the final demo promises):
  - Fixed vs Adaptive live comparison on OLED and PC Station dashboard ($TRAF)
    across 3 traffic scenarios (Balanced, Asymmetric N-S rush, Ped-Heavy).
  - Interactive demand injection (joystick N-S/E-W bursts, SEL crosswalk button,
    potentiometer arrival rate, and shell commands `mode`/`scen`/`spawn`/`cmp`).
  - Fault-safe recovery: `hang leds` triggers IWDG / software ALL-RED reset.

STRETCH (only after target is done, tested, measured):
  - Cut OLED I2C frame cost below 600 bytes/frame via dirty-region updates.
  - Automated multi-seed sweep script in Python generating report plots.

REQUIREMENTS (>= 5):
  #  | what is measured                  | unit | limit       | how
  R1 | Conflicting green/yellow/walk     | cnt  | 0           | host test [1] (180k steps)
  R2 | Wait reduction (Asym N-S 10 min)  | %    | >= 40 %     | host test [5] (76% baseline)
  R3 | Wait reduction (Balanced 10 min)  | %    | >= 15 %     | host test [5] (27% baseline)
  R4 | Anti-starvation max green hold    | ms   | <= 23000 ms | host test [4] (21000 ms)
  R5 | Free RAM headroom on STM32C031C6  | B    | >= 1024 B   | arm-none-eabi-size (1376 B)
  R6 | Stack high-water mark (all tasks) | %    | <= 75 %     | Wokwi `stats` after >= 60 s

HARDWARE: app board as shipped + 8 Wokwi LEDs on GPIOB:
          PB0/PB1/PB2 (N-S R/Y/G), PB6/PB7/PB10 (E-W R/Y/G), PB11/PB12 (Ped R/G)
FAULT I WILL DEMONSTRATE:  `hang leds`  ->  health detects missing `leds` within
          500 ms, stops IWDG refresh, forces LED_SAFE_ALL_RED and resets at 1500 ms.
BIGGEST RISK and the fallback if it happens:
          High I2C OLED flush load (~24 ms at 20 Hz) starving low-prio tasks or
          RAM exceeding 11 KB; fallback is reducing display to 10 Hz / partial clear.
```
