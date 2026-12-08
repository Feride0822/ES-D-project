# 19 — Adaptive Traffic Intersection

Final term project built on the SOC3050 Lesson 19 RTOS template for **ST Nucleo-C031C6** (`STM32C031C6`, Cortex-M0+ at 48 MHz).

The system simulates vehicle (`N-S`, `E-W`) and pedestrian demand at a 4-way intersection, drives 8 hardware LEDs + a 128x64 SSD1306 OLED + a live PC Station dashboard, and compares **Fixed-time** vs **Adaptive** signal control in real time and in deterministic host benchmarks.

## Files

| File | Purpose |
|---|---|
| `sim.h`, `sim.c` | Pure-C vehicle/pedestrian arrival simulator, queues, discharge & wait-time metrics |
| `ctrl.h`, `ctrl.c` | Signal FSM (`PH_NS_GREEN`..`PH_ALL_RED_EW`), walk beside the parallel green, Fixed vs Adaptive timing, safety LED mask |
| `ui.h`, `ui.c` | Pure-C 128x64 OLED schematic, phase timer & Fixed-vs-Adaptive readout |
| `app.h`, `app.c` | Plug-in glue (`app_init`, `app_step`, `app_draw`, `app_telemetry` -> `$TRAF`) |
| `leds.h`, `leds.c` | GPIOB hardware LED driver (`PB0/1/2` N-S, `PB6/7/10` E-W, `PB11/12` Ped) |
| `Main.c`, `sys.h` | RTOS platform: 7 tasks (`input`, `app`, `leds`, `telem`, `display`, `health`, `shell`) |
| `shell.c` | Diagnostics (`stats`, `health`, `scan`, `hang`, `spin`) + `mode`, `scen`, `spawn`, `cmp` |
| `diagram.json`, `wokwi.toml` | Wokwi Nucleo-C031C6 + App Board + 8 traffic LEDs |
| `host/test_app.c` | 40 automated checks (safety fuzz, gap-out, ped-skip, anti-starvation, 10-min benchmarks, sim validation, OLED repaint, 5-seed sweep) |
| `tools/station/views/l19_traffic.py` | PC Station live intersection view + strip charts (`$TRAF`, `$SYS`) |
| `PROPOSAL.md` | Week 1 proposal (requirements R1–R6, hardware map, fault demo) |
| `SIMULATION_REPORT.md` | Member 1 simulation methodology, arrival/discharge tables & fairness results |
| `TEAM_TASKS.md` | 4-member task division, milestones, and GitHub collaboration guide |

## Controls & Shell Commands

- **Button A (`a`)**: Toggle `ADAPTIVE` <-> `FIXED` mode
- **Button B (`b`)**: Reset statistics & restart run
- **Station 3D camera**: `c` cars view, `p` pedestrian view, `o` whole junction (station only; the board does not receive these)
- **Station only**: `v` Fixed and Adaptive side by side (fast mode), `n` / `w` ambulance from N-S / E-W (shell: `emergency ns|ew`, works on the board too)
- **Stick Press SEL (`s`)**: Pedestrian crosswalk request button
- **Joystick Up (`up`)**: Spawn +2 N-S vehicles
- **Joystick Right (`right`)**: Spawn +2 E-W vehicles
- **Joystick Down (`down`)**: Cycle scenario (`BAL` -> `ASYM` -> `PED` -> `RUSH`)
- **Knob (`1`..`5`)**: Arrival demand intensity (`0..1000`)
- **Shell**: `stats`, `health`, `scan`, `cmp`, `mode fixed|adaptive`, `scen bal|asym|ped|rush`, `spawn ns|ew|ped`, `hang <task>`, `spin <task>`, `quiet`, `loud`, `reset`

## Build & Run

```sh
# 1. Host tests (macOS / Linux)
cd projects2026_arm/19_Project_Traffic/host && sh run.sh
#    (Windows: host\run.bat)

# 2. Firmware build (macOS / Linux)
cd projects2026_arm/19_Project_Traffic && sh build.sh
#    (Windows: build.bat)

# 3a. FAST MODE: no Wokwi, same traffic code run on the PC (macOS / Linux)
cd projects2026_arm/19_Project_Traffic/host && sh fast.sh

# 3b. The same, in a native 3D window (Panda3D, downloaded on first run)
cd projects2026_arm/19_Project_Traffic/host && sh real3d.sh

# 3. PC Station dashboard (from repo root, while Wokwi is running)
uv run tools/station/station.py --view traffic
```
