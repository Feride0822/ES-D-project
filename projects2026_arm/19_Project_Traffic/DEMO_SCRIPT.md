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
1. Show the eight LEDs and the OLED. Point to mode, phase countdown and queues.
2. Press down once to select heavy north-south (`ASYM`).
3. Press `a` for `FIXED`, wait, then `a` again for `ADAPT`. Compare `FIX` and `ADP`.
4. Press up a few times to add cars, then `s` for a pedestrian.
5. Type `hang leds`: wait for the health message, all-red, reboot.

**Do not run `spin input`:** Wokwi has no hardware watchdog, so the board freezes.

## Likely questions
- **Why can adaptive be worse?** Each change costs 3 s with nobody moving. We
  found it switching too often under heavy load and fixed the vehicle case.
- **Where does it still lose?** Overloaded pedestrian crossings.
- **Why not a second screen buffer?** It needs 1 KB of RAM and we have about 1 KB
  free; the fingerprints need 64 bytes.
- **Why can't the health task catch `spin input`?** It has lower priority, so it
  never runs.
