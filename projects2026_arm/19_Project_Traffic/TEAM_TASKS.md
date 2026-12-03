# Team Task Division (4 Members) & GitHub Setup

This document splits the **Adaptive Traffic Intersection** project cleanly across **4 team members** with minimal file overlap so everyone can work on separate Git branches and merge via Pull Requests.

---

## 1. File Ownership & Responsibilities

### Member 1 — Traffic & Pedestrian Simulation Engineer
**Primary files:** `sim.h`, `sim.c`
- **Core responsibility:** Realistic vehicle and pedestrian arrival models, queue capacity/overflow handling, saturation discharge rates, and wait-time accounting.
- **Tasks to complete:**
  1. Validate and refine arrival distributions across `SCEN_BALANCED`, `SCEN_ASYM_NS`, `SCEN_PED_HEAVY` (and optionally add a 4th scenario such as `SCEN_RUSH_PEAK` or time-varying burst profile).
  2. Track per-axis metrics separately (`avg_ns_wait_ms`, `avg_ew_wait_ms`, `avg_ped_wait_ms`) so the final report can analyze fairness alongside overall mean wait time.
  3. Verify 64-bit wait-time accumulators never overflow and `sim.c` remains 100% pure integer C (`-Wall -Wextra`, zero warnings).
  4. Produce the simulation methodology section & demand tables for the final report (`Lab.md` B4).

### Member 2 — Adaptive Signal Control & Algorithm Lead
**Primary files:** `ctrl.h`, `ctrl.c`, `app.h`, `app.c`
- **Core responsibility:** Signal state machine, safety invariants, Fixed vs Adaptive timing algorithms, and control-input mapping (`pad_t`).
- **Tasks to complete:**
  1. Tune adaptive parameters (`CTRL_ADAPT_MIN_GREEN_MS`, `CTRL_ADAPT_MAX_GREEN_MS`, extension step, starvation cap, pedestrian batching) across multiple demand levels (`knob = 200, 500, 800`) to maximize wait reduction without starving minor approaches.
  2. Document and verify all state-machine transitions and safety invariants (conflicting greens/yellows/walk mutually exclusive; mandatory yellow + all-red clearance).
  3. Add clean mode-comparison state so switching between `FIXED` and `ADAPTIVE` preserves reproducible baselines.
  4. Write the controller architecture & timing-algorithm analysis in the final report.

### Member 3 — RTOS Platform, Hardware LEDs & Fault-Handling Lead
**Primary files:** `Main.c`, `sys.h`, `shell.c`, `leds.h`, `leds.c`, `diagram.json`
- **Core responsibility:** FreeRTOS/course-OS task scheduling, GPIOB LED hardware integration, CLI shell commands, watchdog/health coverage, and Wokwi simulation.
- **Tasks to complete:**
  1. Run the compiled firmware (`Main.elf`) in Wokwi with `diagram.json` and verify all 8 external LEDs (`PB0/1/2`, `PB6/7/10`, `PB11/12`) match every signal phase.
  2. Capture `stats` after >= 60 s of live Wokwi operation: record real CPU%, `resp avg/max us`, `late`, `overruns`, and verify every task stack high-water mark is `<= 75 %` (adjust `W_*` stack sizes in `Main.c` if needed while keeping `>= 1 KB` RAM headroom).
  3. Test and document fault injection (`hang leds`, `hang display`, `spin input`) in Wokwi, verifying `health` reports missing task within 500 ms and forces `LED_SAFE_ALL_RED` + reset at 1500 ms.
  4. Verify every register/bit name against `stm32c031xx.h` for Report Section 8 ("Facts checked").

### Member 4 — Visualization, Station Dashboard & Verification Lead
**Primary files:** `ui.h`, `ui.c`, `host/test_app.c`, `tools/station/views/l19_traffic.py`, `PROPOSAL.md`
- **Core responsibility:** OLED schematic UI, Python Station live dashboard, automated host test suite, and measurement evidence.
- **Tasks to complete:**
  1. Optimize `ui.c` (`oled_flush()` bus cost) — challenge from Lab Part 5: reduce I2C bytes per frame by avoiding unnecessary full-screen repaints when static borders don't move.
  2. Connect `uv run tools/station/station.py --view traffic` to Wokwi (`rfc2217://localhost:4000`), verify `$TRAF`, `$SYS`, `$FB`, and `$KEY` end-to-end, and capture screenshots for the report/demo.
  3. Expand `host/test_app.c` with multi-seed/multi-knob sweep tests comparing Fixed vs Adaptive wait times and verify all checks pass (`host/run.sh` / `host/run.bat`).
  4. Assemble the Final Report (`Lab.md` B4 sections 1–11) and coordinate the 30-second live demo rehearsal (`Lab.md` B5).

---

## 2. Shared Weekly Milestones

| Week | Goal | Owner(s) | Done Criteria |
|---|---|---|---|
| **W1** | Proposal sign-off & base repo live | All | `PROPOSAL.md` finalized, repo pushed, all 4 members can build & run `host/run.sh` |
| **W2** | Design review (`Lab.md` B3) | M2, M3 | Task table, shared-data/mutex table, memory & timing budget estimates complete |
| **W3** | First Wokwi run + LED verification | M3, M4 | Banner, 8 LEDs blinking accurately, OLED drawing, `stats` saved |
| **W4** | Mid-demo (MVP) | All | Live Fixed vs Adaptive switch in Wokwi + host benchmark passing |
| **W5** | Full measurement & fault demo | M1, M3, M4 | 60 s `stats` log (`<= 75%` stack, 0 overruns), multi-seed comparison table, `hang leds` video/log |
| **W6** | Report PDF + `final` tag + rehearsal | All | Zero warnings on fresh clone, `host/run.sh` & `build.sh` clean, report submitted |

---

## 3. Pushing to a New GitHub Profile & Granting Team Access

Because `19_Project_Traffic` depends on the sibling folders (`projects2026_arm/_build`, `_lib`, `_startup`, `_targets`, and `tools/cmsis`, `tools/station`), push the full `soc3050code` tree to your new GitHub repository:

### Step A — Create a new repository on the new GitHub profile
1. Sign in to the new GitHub account -> **New repository** (e.g., `adaptive-traffic-stm32`, **empty** — do NOT add README/LICENSE/gitignore).
2. Copy the new repo URL: `https://github.com/<NEW_PROFILE>/<NEW_REPO>.git`

### Step B — Point `origin` to the new GitHub repo and push
Run these commands from the repository root (`/Users/user/University/soc3050code`):
```sh
# Check current remotes (optional: keep course repo as 'upstream')
git remote rename origin upstream
git remote add origin https://github.com/<NEW_PROFILE>/<NEW_REPO>.git

# Stage and commit the project base cleanly
git add projects2026_arm/19_Project_Traffic tools/station/views/l19_traffic.py
git commit -m "Start Adaptive Traffic Intersection base (19_Project_Traffic)"

# Push main branch to the new GitHub profile
git push -u origin main
```
*(Note: Leave any unrelated uncommitted changes in lessons `14_Drone_Missions` / `15_Robot_Line_Follower` unstaged, or stash them if you want a completely clean working tree.)*

### Step C — Give access to the other 3 team members
1. On GitHub, open `<NEW_PROFILE>/<NEW_REPO>` -> **Settings** -> **Collaborators** (or **Collaborators and teams**).
2. Click **Add people** and add each teammate's GitHub username or email with **Write** access.
3. Have each teammate clone and work on their own feature branch:
   ```sh
   git clone https://github.com/<NEW_PROFILE>/<NEW_REPO>.git
   cd <NEW_REPO>
   git checkout -b member1-sim      # or member2-ctrl, member3-hw-rtos, member4-ui-tests
   ```
4. Before opening a Pull Request into `main`, every member runs:
   - `cd projects2026_arm/19_Project_Traffic/host && sh run.sh` (or `run.bat`) -> **0 failures**
   - `cd projects2026_arm/19_Project_Traffic && sh build.sh` (or `build.bat`) -> **0 warnings**
