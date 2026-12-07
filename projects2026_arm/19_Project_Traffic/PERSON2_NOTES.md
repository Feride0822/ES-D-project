# Person 2 — Adaptive Traffic Controller

This note documents the controller and application layer for the
STM32C031C6/Wokwi project described in `TEAM_TASKS.md`.

## Owned modules

- `ctrl.c` / `ctrl.h`: fixed and adaptive signal phases, demand-based green
  extensions, gap-out, pedestrian service, and a safe LED mask.
- `app.c` / `app.h`: maps `pad_t` inputs into the model, resets runs when
  comparing modes, exposes the LED mask, and emits `$TRAF` telemetry.

The simulator, GPIO driver, and OLED UI are integration dependencies owned by
the other team members. The focused host tests use small fakes for these
interfaces and do not replace the complete project test suite.

## State-machine transitions

| Current phase | Fixed mode | Adaptive mode |
|---|---|---|
| Startup all-red | Pedestrian walk | Due pedestrian walk, otherwise N-S green |
| N-S green | At 10 s, N-S yellow | After 5 s minimum, gap out, yield to due demand, extend by 2 s, or end at 18 s |
| N-S yellow | After 2 s, all-red | Same |
| All-red after N-S | E-W green | E-W if queued; else serve a pedestrian request or N-S if queued |
| E-W green | At 10 s, E-W yellow | Same green rules as N-S |
| E-W yellow | After 2 s, all-red | Same |
| All-red after E-W | Pedestrian walk | Due pedestrian walk; otherwise choose a queued vehicle approach |
| Pedestrian walk | At 5 s, pedestrian clearance | 3 s, or 5 s when the waiting batch exceeds 3 |
| Pedestrian clearance | N-S green | E-W if its queue is larger; otherwise N-S |

Vehicle-to-vehicle and vehicle-to-walk changes include the 2 s yellow plus
1 s all-red clearance. Pedestrian walk ends in a 2 s clearance phase.
Conflicting movement LEDs are never asserted together, and invalid phase
values map to the all-red LED mask.

Adaptive timing uses the measured defaults in `ctrl.h`:
5 s minimum green, 18 s maximum, 2 s extension, and an 18 s starvation cap.
The host benchmark on the team `main` baseline passed the 10-minute, knob-500
comparison for Balanced, Asymmetric, Pedestrian-Heavy, and Rush-Peak traffic.
Repeat the provided benchmark after changing these parameters; compare both
overall and per-approach waits so an apparent average improvement does not hide
starvation.

Mode changes restart the simulator with the same seed, scenario, and demand
level after saving the outgoing mode's average wait. Scenario changes clear
both comparison results so measurements from different arrival patterns are
not mixed.

## Person 2 host checks

Run `host/run_person2.bat` on Windows or `sh host/run_person2.sh` where a host
GCC is installed. These focused checks cover phase clearances, LED safety,
adaptive gap-out and fairness, fixed/adaptive reset behavior, control mapping,
and telemetry bounds. Also run the full project suite with `host/run.bat` or
`sh host/run.sh`.
