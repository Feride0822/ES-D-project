# Demo script

## Before you start
- [ ] `sh build.sh`: no warnings (Windows: `build.bat`)
- [ ] `sh host/run.sh`: 0 failed
- [ ] Wokwi running, station open: `uv run tools/station/station.py --view traffic`

## 30-second pitch
"Fixed traffic lights give an empty road the same green as a full one. Ours
watches the queues and changes the timing. Same random traffic, same board: in
our heavy north-south test the average wait drops from 22 seconds to 6. It never
shows two conflicting greens, and if the LED task hangs it goes all-red and
restarts."

## Part A: fast mode on the PC (the pictures)
Say first: "this is our traffic and light code running on the laptop, not on the
board." Start with `cd host && sh fast.sh`, then click the 3D picture.

1. Press `p`: people cross the stopped road beside the parallel green; the walk
   flashes and ends before the yellow. Press `c` for the car queues.
2. Press down once (heavy north-south) and `5` (high demand), then `o`.
3. Press `v`: Fixed and Adaptive side by side on the same traffic. Wait 30-60 s
   and point at the two "average wait" figures.
4. Press `v` again, then `w`: an ambulance on E-W. The other road gets yellow and
   all-red before the priority green.

For the realistic picture use `sh real3d.sh` instead (same keys, drag to turn
the camera). It has no side-by-side view: use `fast.sh` for step 3.

## Part B: Wokwi (the board)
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
- **Where does it still lose?** In the 5-seed averages it wins 12 of 12 cases.
- **When do people cross?** Beside the parallel green, while the road they cross
  is stopped. The walk flashes and ends before the yellow.
- **Why not a second screen buffer?** It needs 1 KB of RAM and we have about 1 KB
  free; the fingerprints need 64 bytes.
- **Why can't the health task catch `spin input`?** It has lower priority, so it
  never runs.
