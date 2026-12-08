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

Claude Code (Anthropic) was used for member 4's work: the partial screen flush,
host tests [10] and [11], the starvation-rule change in `ctrl.c`, and drafting
this report and the demo script.

> **TODO team:** add any AI use by members 1 to 3, and what you changed.

## 11. Appendix

> **TODO:** paste a `stats` output from a run of at least 60 s, and the output of
> `host/run.sh`.
