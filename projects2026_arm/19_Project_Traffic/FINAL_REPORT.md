# Adaptive Traffic Intersection: Final Report

Track D. Board: Nucleo-C031C6 (Cortex-M0+, 48 MHz), simulated in Wokwi.
Team of four (roles in `TEAM_TASKS.md`).

## 1. Summary

The firmware simulates cars and pedestrians at a four-way crossing, drives eight
signal LEDs and a 128x64 OLED, and compares a **fixed-time** controller with an
**adaptive** one. On the PC benchmark (seed 2026, demand 500, 10 simulated
minutes) adaptive control cuts mean waiting time by **36 %** (balanced),
**76 %** (heavy north-south), **29 %** (many pedestrians) and **54 %** (rush
peak). Across 5 seeds and 3 demand levels it wins 11 of 12 cases; it loses when
pedestrian crossings are overloaded (section 9).

> **TODO screenshot:** station dashboard while Wokwi runs.

## 2. Requirements and results

| # | Requirement | Limit | Measured | Method | Pass |
|---|---|---|---|---|---|
| R1 | Conflicting green/yellow/walk | 0 | 0 in 180 000 steps | host test [1] | yes |
| R2 | Wait cut, heavy N-S | >= 40 % | 76 % | host test [5] | yes |
| R3 | Wait cut, balanced | >= 15 % | 36 % | host test [5] | yes |
| R4 | Waiting side gets green | <= 23 000 ms | 21 000 ms | host test [4] | yes |
| R5 | Free RAM | >= 1024 B | 1064 B | linker report | yes |
| R6 | Stack high-water mark | <= 75 % | 73 % (before the last changes) | Wokwi `stats` | **re-measure** |

## 3. Architecture

`sim.c` (demand) -> `ctrl.c` (signal phases) -> `app.c` (glue) -> `leds.c`,
`ui.c`, telemetry. `sim`, `ctrl`, `app` and `ui` are plain C and also run on a PC.

```
  [Buttons / Stick / Knob] ---> task_input (100 Hz, P5) ---(irq off: shared_pad)---> task_app (50 Hz, P4)
        [TIM3 Buzzer] <---(snd_req mailbox)---'                                          |
                                                                                   (app_lock)
  [UART2 RX ($KEY)] -----> task_shell (P1) ---(kbd_lock)---> task_input                  v
        |                                                                          [app_state_t]
        +---(app_lock)---> mode/scen/spawn                                           /     |     \
        +---(mirror_lock)--> task_display <-----------------------------------------'      |      '---> task_telem (10 Hz, P3)
                                  |   (copies snap under app_lock,                         |             ($TRAF, $SYS via print_lock)
                                  |    draws unlocked, flushes I2C1                        |
                                  |    under bus_lock + $FB mirror)                        v
                                  v                                               task_leds (20 Hz, P3)
                           [SSD1306 OLED]                                          (GPIOB BSRR: 8 LEDs)

  All 5 periodic tasks --(health_beat[i])--> task_health (4 Hz, P1) ---> [IWDG + LD4 PA5 / sys_reset()]
```

| Task | Priority | Period | Job |
|---|---|---|---|
| input | 5 | 10 ms | buttons, stick, knob, keys, buzzer |
| app | 4 | 20 ms | simulation and controller step |
| leds | 3 | 50 ms | eight signal LEDs |
| telem | 3 | 100 ms | `$TRAF`, and `$SYS` once a second |
| display | 2 | 50 ms | OLED and screen mirror |
| health | 1 | 250 ms | feeds the watchdog only if all five above ran |
| shell | 1 | on input | commands |

| Shared data | Writer | Readers | Protection |
|---|---|---|---|
| application state | app, shell | leds, telem, display, shell | `app_lock` (display copies it, then draws unlocked) |
| pad events | input | app | interrupts off for the copy |
| keyboard state | input, shell | input | `kbd_lock` |
| serial output | several | - | `print_lock` |
| I2C bus | display, shell | - | `bus_lock` |
| screen mirror | display, shell | - | `mirror_lock` |

Priorities follow urgency: input must not miss a press, the controller must keep
time, and the screen can wait.

**Adaptive rules.** Green lasts 5 to 18 s. It ends early when its road is empty
and someone else is waiting. A vehicle waiting over 18 s ends the opposite green
after 10 s; a pedestrian waiting over 18 s ends it after 5 s. Every change goes
through 2 s yellow and 1 s all-red.

## 4. Timing

Measured in Wokwi over 131 s by `stats` **before** the screen and controller
changes of section 6 (`MEMBER3_NOTES.md`):

| Task | CPU % | Response avg / max (µs) | Overruns |
|---|---|---|---|
| input | 0.0 | 239 / 270 | 0 |
| app | 0.0 | 390 / 415 | 0 |
| leds | 0.7 | 964 / 3106 | 0 |
| telem | 2.2 | 2954 / 4504 | 0 |
| display | 73.8 | 29069 / 35315 | 0 |

Idle was 22.9 %. The display task cost far more than the others because Wokwi's
I2C runs at about 100 kHz and every frame resent the whole screen (1088 bytes),
so it managed about 4.8 frames/s instead of 20.

**Change:** `oled_flush_changed()` keeps a fingerprint of each half page and
sends only the halves that differ. In the PC test the average frame fell from
1088 to **111 bytes**, and a simulated panel matched on all 1200 frames.

> **TODO measure in Wokwi:** display CPU %, frame rate, idle, bytes per second.

## 5. Memory

FLASH 24 488 B of 32 KB (74.7 %). RAM 11 224 B of 12 KB (91.3 %).

| Task | Stack used / size (words), before the last changes |
|---|---|
| input | 34 / 160 |
| app | 56 / 240 |
| leds | 32 / 96 |
| telem | 182 / 272 |
| display | 162 / 224 |
| health | 48 / 240 |
| shell | 170 / 320 |

> **TODO measure in Wokwi:** the display stack with the new flush.

## 6. Testing

`host/run.sh`: 36 checks, 0 failed, 1 case printed as a known limit.
`host/run_person2.sh`: 26 checks, 0 failed.

Mean wait over 5 seeds, 10 simulated minutes each:

| Scenario | Demand | Fixed (s) | Adaptive (s) | Cut | Seeds won |
|---|---|---|---|---|---|
| Balanced | 200 | 10.7 | 6.9 | 35 % | 5/5 |
| Balanced | 500 | 13.2 | 8.8 | 34 % | 5/5 |
| Balanced | 800 | 32.7 | 29.4 | 11 % | 5/5 |
| Heavy N-S | 200 | 13.8 | 5.8 | 59 % | 5/5 |
| Heavy N-S | 500 | 36.7 | 8.9 | 76 % | 5/5 |
| Heavy N-S | 800 | 37.6 | 21.7 | 43 % | 5/5 |
| Pedestrians | 200 | 11.0 | 7.6 | 31 % | 5/5 |
| Pedestrians | 500 | 12.5 | 10.0 | 21 % | 5/5 |
| Pedestrians | 800 | 25.2 | 33.9 | **-34 %** | 0/5 |
| Rush peak | 200 | 11.3 | 6.6 | 42 % | 5/5 |
| Rush peak | 500 | 17.2 | 9.3 | 47 % | 5/5 |
| Rush peak | 800 | 33.9 | 33.0 | 3 % | 3/5 |

**What the sweep found.** The single-seed benchmark passed while adaptive was up
to 92 % worse than fixed at high demand. With long queues, the 18 s starvation
rule fired on every green and cut it to 5 s, losing time to yellow and all-red.
Requiring 10 s of green before the vehicle rule acts fixed five of six failing
cases. Demand 200 results are unaffected in practice.

**Wokwi observations** (before the last changes): all eight LEDs matched every
phase in both modes, with never two greens.

## 7. Faults

| Fault | Defined behaviour | Seen in Wokwi |
|---|---|---|
| `hang leds` | health reports it, forces all-red, resets | reported in ~200 ms, reset ~1.65 s after the command |
| `hang display` | same | reported in ~250 ms, reset ~1.75 s after the command |
| `spin input` | hardware watchdog resets the chip | **no recovery**: Wokwi has no IWDG |

A highest-priority task stuck in a loop starves the health task, so only the
hardware watchdog can catch it.

## 8. Facts checked

Register and bit names against `stm32c031xx.h`: full tables in
`MEMBER3_NOTES.md`.

## 9. What was not verified

- Nothing ran on real hardware.
- The new screen flush and controller rule have **not been run in Wokwi**; the
  timing and stack figures above are older.
- Adaptive loses when pedestrian crossings are overloaded (demand 800). The
  pedestrian starvation rule still ends greens at 5 s there.
- Rush peak at demand 800 is close to a tie.
- Demand is a model, not recorded traffic.
- Wokwi ignores `__disable_irq()`, so the pad-event copy is unprotected there.
- The host tests used Apple's compiler; the firmware used `arm-none-eabi-gcc`
  16.2.0 on macOS.

## 10. AI use

- **Member 1 (Simulation & Base Scaffold):** Gemini (Antigravity) was used to scaffold the `19_Project_Traffic` template copy, implement `sim.h`/`sim.c` (`SCEN_RUSH_PEAK`, per-axis accumulators, overflow tracking), write `SIMULATION_REPORT.md`, and add host test `[9]`; arrival rates, queueing capacity math, and 64-bit checks were tuned and verified via `host/run.sh`.
- **Member 2 (Controller & App Layer):** GitHub Copilot was used while structuring `ctrl.h`/`ctrl.c`, `app.h`/`app.c`, `PERSON2_NOTES.md`, and the isolated `host/test_person2.c` harness (`26` checks); state transitions and safety clearances were verified independently.
- **Member 3 (RTOS, LEDs & Wokwi Bring-up):** *(Member 3: fill in any AI tool used for `Main.c` / `MEMBER3_NOTES.md`, or write "None".)*
- **Member 4 (OLED Flush, Sweep & Report):** Claude Code (Anthropic) was used for the partial screen flush (`oled_flush_changed()`), host tests `[10]` and `[11]`, the starvation-rule change in `ctrl.c`, and drafting this report and `DEMO_SCRIPT.md`.

## 11. Appendix

### Host Test Output (`sh host/run.sh`)

```text
host verification tests for "traffic" (Adaptive Traffic Intersection)

[1] safety invariant: 1 hour (180 000 steps) of random inputs
  PASS  conflicting green/yellow/walk LEDs on 0/180000 steps
  PASS  illegal green-to-conflict transitions: 0

[2] pedestrian skip: 0 pedestrians waiting -> Adaptive skips WALK
  PASS  Adaptive entered PED_WALK 0 times (ped_skips=2)
  PASS  Fixed entered PED_WALK for 500 steps despite 0 pedestrians

[3] adaptive gap-out: empty N-S switches sooner than Fixed 10 000 ms
  PASS  N-S green terminated at 5000 ms (expected 5000 ms min-green, vs Fixed 10000 ms)

[4] anti-starvation: heavy N-S stream still serves waiting E-W
  PASS  E-W received green at 21000 ms despite continuous N-S queue (limit 23000 ms)

[5] comparison benchmark: Fixed vs Adaptive over 10 minutes (600 000 ms) per scenario
  PASS  BALANCED  : Fixed=12816 ms (NS=14248 EW=12037 PD= 9912 max=117180 srv=306) vs Adapt= 8128 ms (NS= 8084 EW= 7782 PD= 9759 max= 25060 srv=311) -> 36% cut
  PASS  ASYM N-S  : Fixed=34664 ms (NS=43946 EW=10775 PD=10413 max=428060 srv=257) vs Adapt= 8051 ms (NS= 7278 EW= 9293 PD=13020 max= 22940 srv=298) -> 76% cut
  PASS  PED-HEAVY : Fixed=12752 ms (NS=13095 EW=11893 PD=13237 max= 69180 srv=375) vs Adapt= 8951 ms (NS=10546 EW= 8443 PD= 7927 max= 35740 srv=377) -> 29% cut
  PASS  RUSH-PEAK : Fixed=17260 ms (NS=17089 EW=19242 PD=10956 max= 94940 srv=348) vs Adapt= 7781 ms (NS= 7916 EW= 7144 PD= 9569 max= 38120 srv=350) -> 54% cut

[6] determinism: same seed + same inputs = identical $TRAF telemetry
  PASS  run 1 "TRAF,120,0,0,5,8,6,4,0,0,80,120,0,80,0" == run 2 "TRAF,120,0,0,5,8,6,4,0,0,80,120,0,80,0"

[7] OLED draw & $TRAF telemetry size check
  PASS  intersection OLED drew 1289 lit pixels (1088 I2C bytes)
  PASS  longest $TRAF body 43/80 bytes: "TRAF,20,1,0,5,9,2,2,0,0,20,20,0,0,20"

[8] health: 5 watched tasks (input, app, leds, display, telem)
  PASS  all 5 beating: verdict 0, 4 feeds
  PASS  missing bitmap 0x04 (expected 0x04: leds)
  PASS  starved at 1250 ms, forced reset at 2500 ms

[9] simulation model: arrival rates, queue overflow, per-axis invariants & 64-bit safety
  PASS  RUSH slot 0 (10s): NS=460 mHz > EW=100 mHz
  PASS  RUSH slot 1 (50s): EW=460 mHz > NS=100 mHz
  PASS  RUSH slot 2 (90s): Ped=180 mHz surge
  PASS  queue cap=20 enforced (dropped_ns=7, dropped_ped=3)
  PASS  1h ASYM arrivals: NS=1466 (~1512), EW=309 (~324), PED=174 (~162)
  PASS  per-axis invariants hold (avg NS=8446 EW=10063 PED=11184 ms)
  PASS  64-bit wait accumulator exceeded UINT32_MAX cleanly (5000000000 ms)

[10] OLED partial repaint over 60 s at 20 frames/s
  PASS  panel matched the framebuffer on all 1200 frames
  PASS  average 111 I2C bytes/frame (full repaint: 1088)

[11] sweep: mean wait over 5 seeds, 10 min per run
  PASS  BAL  knob 200: Fixed  10677 ms, Adaptive   6943 ms ( 35% cut, 5/5 seeds)
  PASS  BAL  knob 500: Fixed  13249 ms, Adaptive   8816 ms ( 34% cut, 5/5 seeds)
  PASS  BAL  knob 800: Fixed  32684 ms, Adaptive  29363 ms ( 11% cut, 5/5 seeds)
  PASS  ASYM knob 200: Fixed  13805 ms, Adaptive   5751 ms ( 59% cut, 5/5 seeds)
  PASS  ASYM knob 500: Fixed  36676 ms, Adaptive   8872 ms ( 76% cut, 5/5 seeds)
  PASS  ASYM knob 800: Fixed  37574 ms, Adaptive  21721 ms ( 43% cut, 5/5 seeds)
  PASS  PED  knob 200: Fixed  10986 ms, Adaptive   7622 ms ( 31% cut, 5/5 seeds)
  PASS  PED  knob 500: Fixed  12528 ms, Adaptive   9977 ms ( 21% cut, 5/5 seeds)
  KNOWN LIMIT  PED  knob 800: Fixed  25245 ms, Adaptive  33893 ms (-34% cut, 0/5 seeds)
  PASS  RUSH knob 200: Fixed  11298 ms, Adaptive   6632 ms ( 42% cut, 5/5 seeds)
  PASS  RUSH knob 500: Fixed  17187 ms, Adaptive   9272 ms ( 47% cut, 5/5 seeds)
  PASS  RUSH knob 800: Fixed  33908 ms, Adaptive  33019 ms (  3% cut, 3/5 seeds)

36 checks, 0 failed
```

### Person 2 Focused Suite (`sh host/run_person2.sh`)

```text
26 checks, 0 failed
```

### Wokwi `stats` Capture (131,478 ms Window — Pre-Partial-Flush Baseline from `MEMBER3_NOTES.md`)

> **TODO (final live Wokwi session):** Re-run `stats` after >= 60 s with the current `Main.elf` (`oled_flush_changed()`) and replace/append the block below.

```text
Window: 131 478 ms
input   pri 5   0.0%   34/160 words   10 ms  13144  239/270 us    0 ms  0 over
app     pri 4   0.0%   56/240 words   20 ms   6572  390/415 us    0 ms  0 over
leds    pri 3   0.7%   32/96  words   50 ms   2629  964/3106 us   2 ms  0 over
telem   pri 3   2.2%  182/272 words  100 ms   1314  2954/4504 us  1 ms  0 over
display pri 2  73.8%  162/224 words   50 ms    631  29069/35315 us 3 ms 0 over
health  pri 1   0.0%   48/240 words  250 ms
shell   pri 1   0.1%  170/320 words
idle    pri 0  22.9%   16/64  words
switches 198053, i2c errors 0, oled 1277616 bytes in 1238 flushes, uart tx waits 2313, rx dropped 0
```
