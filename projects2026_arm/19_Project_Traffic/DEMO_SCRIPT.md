# Demo script

## Before you start
- [ ] `sh build.sh`: no warnings (Windows: `build.bat`)
- [ ] `sh host/run.sh`: 0 failed
- [ ] Wokwi running, station open: `uv run tools/station/station.py --view traffic`

## 30-second pitch
"Fixed traffic lights give an empty road the same green as a full one. Ours
watches the queues and changes the timing. Same random traffic, same board: in
our heavy north-south test the average wait drops from 35 seconds to 8. It never
shows two conflicting greens, and if the LED task hangs it goes all-red and
restarts."

## Live steps
1. Show the eight LEDs and the OLED. Left half: the map (cars queued on each
   arm, each arm's own traffic light). Right half: mode, phase, countdown bar.
2. Press down once to select heavy north-south (`ASYM`).
3. Press `a` for `FIXED`, wait, then `a` again for `ADAPT`. Compare the `FIXED`
   and `ADAPT` rows under `WAIT (sec)` (the running mode's row is highlighted).
4. Press up a few times to add cars, then `s` for a pedestrian.
5. Type `hang leds`: wait for the health message, all-red, reboot.

**Do not run `spin input`:** Wokwi has no hardware watchdog, so the board freezes.

## Likely questions
- **Why can adaptive be worse?** Each change costs 3 s with nobody moving. We
  found it switching too often under heavy load and fixed the vehicle case.
- **Where does it still lose?** Nowhere in our sweep: 12 of 12 cases, every
  seed. Overloaded crossings used to lose by 34 %; letting pedestrians walk
  after either green, for as long as the queue needs, made it a 40 % win.
- **Why not a second screen buffer?** It needs 1 KB of RAM and we have about 1 KB
  free; the fingerprints need 64 bytes.
- **Why can't the health task catch `spin input`?** It has lower priority, so it
  never runs.
