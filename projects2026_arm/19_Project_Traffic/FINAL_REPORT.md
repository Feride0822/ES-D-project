# Adaptive Traffic Intersection: Final Report

Track D. Board: Nucleo-C031C6 (Cortex-M0+, 48 MHz), simulated in Wokwi.
Team of four (roles in `TEAM_TASKS.md`).

## 1. Summary

The firmware simulates cars and pedestrians at a four-way crossing, drives eight
signal LEDs and a 128x64 OLED, and compares a **fixed-time** controller with an
**adaptive** one. On the PC benchmark (seed 2026, demand 500, 10 simulated
minutes) adaptive control cuts mean waiting time by **18 %** (balanced),
**60 %** (heavy north-south), **21 %** (many pedestrians) and **38 %** (rush
peak). Averaged over 5 seeds it wins 12 of 12 scenario and demand cases
(section 6).

Pedestrians cross a road while its cars are red, beside the parallel green:
north-south green opens the crossings over the east-west road, and the reverse.

> **TODO screenshot:** station dashboard while Wokwi runs.

## 2. Requirements and results

| # | Requirement | Limit | Measured | Method | Pass |
|---|---|---|---|---|---|
| R1 | Conflicting green/yellow/walk | 0 | 0 in 180 000 steps | host test [1] | yes |
| R2 | Wait cut, heavy N-S | >= 40 % | 60 % | host test [5] | yes |
| R3 | Wait cut, balanced | >= 15 % | 18 % | host test [5] | yes |
| R4 | Waiting side gets green | <= 23 000 ms | 21 000 ms | host test [4] | yes |
| R5 | Free RAM | >= 1024 B | 1048 B | linker report | yes |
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

**Walk rule.** There is no separate pedestrian phase. A walk runs beside a
vehicle green, on the crossings over the stopped road, then flashes for 2 s and
ends before the green turns yellow. Fixed mode gives a 5 s walk with every
green. Turning cars are not modelled; a real junction would have to make them
give way.

**Adaptive rules.** Green lasts 5 to 24 s, and never ends during a walk or its
clearance. It ends as soon as its road is empty and anyone wants the other one.
A vehicle or pedestrian waiting over 18 s for the other direction ends it after
16 s. A walk is given only if someone is waiting, sized to the queue (1 s +
0.45 s a person, 3 to 9 s). Every change goes through 2 s yellow and 1 s
all-red.

**Emergency vehicle.** `emergency ns|ew` (station keys `n`, `w`) gives that
road priority in both modes. A walk on the other road is shortened to its 2 s
clearance, then the normal yellow and all-red run, and the green is held for
8 s. Host test [12]: 400 calls at different moments, green within 5.0 s, no
unsafe LED state, no walk cut off.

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
1088 to **76 bytes**, and a simulated panel matched on all 1200 frames.

> **TODO measure in Wokwi:** display CPU %, frame rate, idle, bytes per second.

## 5. Memory

FLASH 25 764 B of 32 KB (78.6 %). RAM 11 240 B of 12 KB (91.5 %). The health
task's stack was trimmed from 240 to 232 words to keep R5.

| Task | Stack used / size (words), before the last changes |
|---|---|
| input | 34 / 160 |
| app | 56 / 240 |
| leds | 32 / 96 |
| telem | 182 / 272 |
| display | 162 / 224 |
| health | 48 / 232 |
| shell | 170 / 320 |

> **TODO measure in Wokwi:** the display stack with the new flush.

## 6. Testing

`host/run.sh`: 40 checks, 0 failed.
`host/run_person2.sh`: 26 checks, 0 failed.

Mean wait over 5 seeds, 10 simulated minutes each:

| Scenario | Demand | Fixed (s) | Adaptive (s) | Cut | Seeds won |
|---|---|---|---|---|---|
| Balanced | 200 | 6.9 | 5.3 | 24 % | 5/5 |
| Balanced | 500 | 7.7 | 6.3 | 19 % | 5/5 |
| Balanced | 800 | 11.5 | 8.2 | 29 % | 5/5 |
| Heavy N-S | 200 | 7.8 | 4.7 | 39 % | 5/5 |
| Heavy N-S | 500 | 21.7 | 6.2 | 72 % | 5/5 |
| Heavy N-S | 800 | 30.1 | 10.0 | 67 % | 5/5 |
| Pedestrians | 200 | 7.2 | 5.5 | 24 % | 5/5 |
| Pedestrians | 500 | 7.8 | 6.5 | 17 % | 5/5 |
| Pedestrians | 800 | 9.9 | 7.5 | 25 % | 5/5 |
| Rush peak | 200 | 7.1 | 5.1 | 29 % | 5/5 |
| Rush peak | 500 | 9.9 | 6.6 | 34 % | 5/5 |
| Rush peak | 800 | 16.5 | 8.9 | 47 % | 5/5 |

**What the sweep found.** The single-seed benchmark passed while adaptive was up
to 92 % worse than fixed at high demand. With long queues, the 18 s starvation
rule fired on every green and cut it to 5 s, losing time to yellow and all-red.
Requiring 10 s of green before the vehicle rule acts fixed five of six failing
cases. Demand 200 results are unaffected in practice.

**Second tuning pass.** A 20-seed sweep of all 12 cases (mean adaptive wait
15.5 s before) showed four sources of lost time, each fixed in `ctrl.c`:

| Change | Why |
|---|---|
| Gap out when the road is empty and *anyone* waits (was: 2 cars or 6 s) | a lone car on the other road waited for nothing |
| Drop the "other queue 4 longer" rule | it cut greens at 8 s under load; each switch costs ~3.6 s with nobody moving |
| Starving-vehicle rule acts after 16 s of green (was 10 s); max green 24 s (was 18 s) | under saturation every green was 10 s, ~25 % of each cycle lost |
| Walk after either road's green, sized to the queue | pedestrians waited a whole cycle, then a 3-5 s walk left some behind |

Over the same 20 seeds the mean adaptive wait fell from 15.5 s to 10.4 s and
the mean pedestrian wait from 10.5 s to 8.0 s. The overloaded-crossing case
(pedestrians, demand 800) went from 34 % worse than fixed to 40 % better.

**Parallel walk rule.** Replacing the all-stop pedestrian phase with walks
beside the parallel green made **fixed timing much better too**, because it no
longer spends a whole phase on pedestrians. The adaptive cuts are therefore
smaller than in the passes above (17 to 72 % now), against a stronger
baseline. With the first version of the new rule, adaptive was 21 % worse than
fixed for pedestrians at demand 800: a waiting pedestrian cut every green after
5 s. Holding pedestrians to the same 16 s floor as vehicles fixed it. This was
tuned on the same seeds that report it.

**Wokwi observations** (before the walk rule changed): all eight LEDs matched
every phase in both modes, with never two greens.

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
- The parallel walk rule was tested on the PC only; **not run in Wokwi**.
- The board has one walk LED pair; it shows the crossings beside whichever
  road is green.
- The new screen flush and controller rule have **not been run in Wokwi**; the
  timing and stack figures above are older.
- The second tuning pass (section 6) was measured on the PC only; it has
  **not been run in Wokwi**.
- At demand 800 queues still reach the 20-car cap and a few arrivals are
  dropped (under 5 per 10 minutes on average), which flatters both modes.
- Demand is a model, not recorded traffic.
- Wokwi ignores `__disable_irq()`, so the pad-event copy is unprotected there.
- The host tests used Apple's compiler; the firmware used `arm-none-eabi-gcc`
  16.2.0 on macOS.

## 10. AI use

- **Member 1 (Simulation & Base Scaffold):** Gemini (Antigravity) was used to scaffold the `19_Project_Traffic` template copy, implement `sim.h`/`sim.c` (`SCEN_RUSH_PEAK`, per-axis accumulators, overflow tracking), write `SIMULATION_REPORT.md`, and add host test `[9]`; arrival rates, queueing capacity math, and 64-bit checks were tuned and verified via `host/run.sh`.
- **Member 2 (Controller & App Layer):** GitHub Copilot was used while structuring `ctrl.h`/`ctrl.c`, `app.h`/`app.c`, `PERSON2_NOTES.md`, and the isolated `host/test_person2.c` harness (`26` checks); state transitions and safety clearances were verified independently.
- **Member 3 (RTOS, LEDs & Wokwi Bring-up):** *(Member 3: fill in any AI tool used for `Main.c` / `MEMBER3_NOTES.md`, or write "None".)*
- **Member 4 (OLED Flush, Sweep & Report):** Claude Code (Anthropic) was used for the partial screen flush (`oled_flush_changed()`), host tests `[10]` and `[11]`, the starvation-rule change in `ctrl.c`, and drafting this report and `DEMO_SCRIPT.md`.
- **Screen redesign and second tuning pass:** Claude Code (Anthropic) rewrote the OLED layout (`ui.c`) and the station view (`tools/station/views/l19_traffic.py`), and made the controller changes in section 6's second tuning pass, checked with the host tests and a 20-seed sweep. *(Team: name the member who asked for this.)*
- **3D station view, fast mode and parallel walk rule:** Claude Code (Anthropic) wrote the 3D view, `host/fast.c`, and changed `sim`, `ctrl`, `app`, `ui` and both test suites for walks beside the parallel green. *(Team: name the member who asked for this.)*

## 11. Appendix

### Host Test Output (`sh host/run.sh`)

```text
host verification tests for "traffic" (Adaptive Traffic Intersection)

[1] safety invariant: 1 hour (180 000 steps) of random inputs
  PASS  conflicting green/yellow/walk LEDs on 0/180000 steps
  PASS  walk cut straight to yellow without clearance: 0
  PASS  illegal green-to-conflict transitions: 0

[2] pedestrian skip: 0 pedestrians waiting -> Adaptive skips WALK
  PASS  Adaptive entered PED_WALK 0 times (ped_skips=3)
  PASS  Fixed entered PED_WALK for 1250 steps despite 0 pedestrians

[3] adaptive gap-out: empty N-S switches sooner than Fixed 10 000 ms
  PASS  N-S green terminated at 5000 ms (expected 5000 ms min-green, vs Fixed 10000 ms)

[4] anti-starvation: heavy N-S stream still serves waiting E-W
  PASS  E-W received green at 21000 ms despite continuous N-S queue (limit 23000 ms)

[5] comparison benchmark: Fixed vs Adaptive over 10 minutes (600 000 ms) per scenario
  PASS  BALANCED  : Fixed= 7185 ms (NS= 7310 EW= 6418 PD= 9857 max= 59540 srv=311) vs Adapt= 5836 ms (NS= 5373 EW= 6107 PD= 6698 max= 28500 srv=312) -> 18% cut
  PASS  ASYM N-S  : Fixed=13441 ms (NS=15698 EW= 6081 PD= 8885 max=153420 srv=297) vs Adapt= 5344 ms (NS= 4963 EW= 6757 PD= 5654 max= 18200 srv=301) -> 60% cut
  PASS  PED-HEAVY : Fixed= 7524 ms (NS= 7197 EW= 6441 PD= 8849 max=152290 srv=379) vs Adapt= 5871 ms (NS= 5546 EW= 5865 PD= 6182 max= 56690 srv=381) -> 21% cut
  PASS  RUSH-PEAK : Fixed=10587 ms (NS= 9112 EW=12084 PD= 9803 max= 50980 srv=352) vs Adapt= 6560 ms (NS= 6734 EW= 6081 PD= 7689 max= 33000 srv=352) -> 38% cut

[6] determinism: same seed + same inputs = identical $TRAF telemetry
  PASS  run 1 "TRAF,120,0,0,5,8,6,4,0,0,80,120,0,80,0,0,0,0" == run 2 "TRAF,120,0,0,5,8,6,4,0,0,80,120,0,80,0,0,0,0"

[7] OLED draw & $TRAF telemetry size check
  PASS  intersection OLED drew 2500 lit pixels (1088 I2C bytes)
  PASS  longest $TRAF body 49/80 bytes: "TRAF,20,1,0,5,9,2,2,0,0,20,20,0,0,20,0,0,0"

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
  PASS  per-axis invariants hold (avg NS=6091 EW=7182 PED=8196 ms)
  PASS  64-bit wait accumulator exceeded UINT32_MAX cleanly (5000000000 ms)

[10] OLED partial repaint over 60 s at 20 frames/s
  PASS  panel matched the framebuffer on all 1200 frames
  PASS  average 75 I2C bytes/frame (full repaint: 1088)

[11] sweep: mean wait over 5 seeds, 10 min per run
  PASS  BAL  knob 200: Fixed   6938 ms, Adaptive   5321 ms ( 24% cut, 5/5 seeds)
  PASS  BAL  knob 500: Fixed   7692 ms, Adaptive   6251 ms ( 19% cut, 5/5 seeds)
  PASS  BAL  knob 800: Fixed  11529 ms, Adaptive   8240 ms ( 29% cut, 5/5 seeds)
  PASS  ASYM knob 200: Fixed   7770 ms, Adaptive   4741 ms ( 39% cut, 5/5 seeds)
  PASS  ASYM knob 500: Fixed  21677 ms, Adaptive   6241 ms ( 72% cut, 5/5 seeds)
  PASS  ASYM knob 800: Fixed  30060 ms, Adaptive   9979 ms ( 67% cut, 5/5 seeds)
  PASS  PED  knob 200: Fixed   7244 ms, Adaptive   5546 ms ( 24% cut, 5/5 seeds)
  PASS  PED  knob 500: Fixed   7762 ms, Adaptive   6463 ms ( 17% cut, 5/5 seeds)
  PASS  PED  knob 800: Fixed   9940 ms, Adaptive   7512 ms ( 25% cut, 5/5 seeds)
  PASS  RUSH knob 200: Fixed   7111 ms, Adaptive   5108 ms ( 29% cut, 5/5 seeds)
  PASS  RUSH knob 500: Fixed   9875 ms, Adaptive   6609 ms ( 34% cut, 5/5 seeds)
  PASS  RUSH knob 800: Fixed  16479 ms, Adaptive   8868 ms ( 47% cut, 5/5 seeds)

[12] emergency vehicle: green within 8 s from any moment, both modes
  PASS  unsafe LEDs 0, walks cut to yellow 0
  PASS  400 calls: worst wait for green 5001 ms, late 0, short or stuck 0

40 checks, 0 failed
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
