/*
 * host/test_app.c - Host verification & Fixed-vs-Adaptive benchmark harness.
 *
 * Compiles the exact pure-C files (app.c, sim.c, ctrl.c, ui.c, health.c,
 * _lib/oled.c) with the PC's gcc and runs deterministic checks:
 *   [1] Signal safety invariant over 1 hour of random demand/controls
 *   [2] Adaptive pedestrian-skip when no pedestrians are waiting
 *   [3] Adaptive gap-out when active lane empties early
 *   [4] Anti-starvation guarantee under continuous asymmetric load
 *   [5] Fixed vs Adaptive waiting-time comparison across 3 scenarios (10 min each)
 *   [6] Determinism (same seed + same inputs -> identical $TRAF line)
 *   [7] OLED drawing & $TRAF telemetry buffer bounds
 *   [8] Health watchdog monitor for 5 watched tasks (incl. leds)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app.h"
#include "health.h"
#include "oled.h"
#include "i2c.h"

/* ---- Fake platform ------------------------------------------------------ */
static uint32_t sounds, sound_hz_last;
void app_sound(uint32_t hz, uint32_t ms) { (void)ms; sounds++; sound_hz_last = hz; }

static uint32_t i2c_bytes;
/* Fake SSD1306: follows the column/page window and stores the pixel bytes. */
static uint8_t panel[OLED_PAGES][OLED_W];
static unsigned col0, col1 = OLED_W - 1, col, page;

int i2c_write_read(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
    (void)addr; (void)r; (void)rn;
    i2c_bytes += (uint32_t)wn;
    if (wn == 7 && w[0] == 0x00 && w[1] == 0x21) {
        col0 = col = w[2]; col1 = w[3]; page = w[5];
    } else if (wn > 1 && w[0] == 0x40) {
        for (size_t i = 1; i < wn; i++) {
            panel[page][col] = w[i];
            col = (col == col1) ? col0 : col + 1u;
        }
    }
    return I2C_OK;
}

/* ---- CHECK macro (single evaluation) ------------------------------------ */
static int failures, checks;
#define CHECK(cond, ...) do {                                         \
        int ok_ = (cond);                                             \
        checks++;                                                     \
        printf("  %s  ", ok_ ? "PASS" : "FAIL");                      \
        printf(__VA_ARGS__);                                          \
        printf("\n");                                                 \
        if (!ok_) { failures++; }                                     \
    } while (0)

/* ---- Scripted inputs ---------------------------------------------------- */
static pad_t pad_idle(void)
{
    pad_t p;
    memset(&p, 0, sizeof p);
    p.knob = 500;
    p.adc_ok = 1;
    return p;
}

static uint32_t rng = 12345u;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static pad_t pad_random(void)
{
    pad_t p = pad_idle();
    p.x = (int16_t)((int32_t)(rnd() % 201u) - 100);
    p.y = (int16_t)((int32_t)(rnd() % 201u) - 100);
    p.knob = (int16_t)(rnd() % 1001u);
    if (rnd() % 500u == 0u) { p.pressed |= PAD_A; }
    if (rnd() % 200u == 0u) { p.pressed |= PAD_SEL; }
    if (rnd() % 4000u == 0u) { p.pressed |= PAD_B; }
    return p;
}

static int leds_safe(uint8_t mask)
{
    int ns_go  = (mask & (LED_NS_G | LED_NS_Y)) != 0;
    int ew_go  = (mask & (LED_EW_G | LED_EW_Y)) != 0;
    int ped_go = (mask & LED_PED_G) != 0;
    if (ns_go && ew_go) { return 0; }
    /* Walk only beside exactly one steady green, never with a yellow. */
    if (ped_go && (((mask & LED_NS_G) != 0) == ((mask & LED_EW_G) != 0))) { return 0; }
    if (ped_go && (mask & (LED_NS_Y | LED_EW_Y))) { return 0; }
    return 1;
}

/* [1] Signal safety invariant over 1 hour of random controls */
static void test_safety_fuzz(void)
{
    printf("\n[1] safety invariant: 1 hour (180 000 steps) of random inputs\n");
    app_init(7);
    const uint32_t n = 3600u * 1000u / APP_PERIOD_MS;
    uint32_t unsafe = 0u, bad_trans = 0u;
    uint8_t prev_phase = app_state()->ctrl.phase;
    ctrl_walk_t prev_walk = CTRL_WALK_OFF;
    uint32_t cut_walks = 0u;
    for (uint32_t i = 0; i < n; i++) {
        pad_t p = pad_random();
        app_step(APP_PERIOD_MS, &p);
        uint8_t mask = app_led_mask();
        if (!leds_safe(mask)) { unsafe++; }
        uint8_t cur_phase = app_state()->ctrl.phase;
        if ((cur_phase == PH_NS_YELLOW || cur_phase == PH_EW_YELLOW) &&
            cur_phase != prev_phase && prev_walk == CTRL_WALK_ON) {
            cut_walks++;
        }
        prev_walk = ctrl_walk(&app_state()->ctrl);
        if (cur_phase != prev_phase) {
            /* A green may only end through its yellow. */
            if (prev_phase == PH_NS_GREEN && cur_phase != PH_NS_YELLOW && !(p.pressed & (PAD_A | PAD_B))) {
                bad_trans++;
            }
            if (prev_phase == PH_EW_GREEN && cur_phase != PH_EW_YELLOW && !(p.pressed & (PAD_A | PAD_B))) {
                bad_trans++;
            }
            prev_phase = cur_phase;
        }
    }
    CHECK(unsafe == 0u, "conflicting green/yellow/walk LEDs on %lu/%lu steps",
          (unsigned long)unsafe, (unsigned long)n);
    CHECK(cut_walks == 0u, "walk cut straight to yellow without clearance: %lu",
          (unsigned long)cut_walks);
    CHECK(bad_trans == 0u, "illegal green-to-conflict transitions: %lu",
          (unsigned long)bad_trans);
}

/* [2] Adaptive skips empty pedestrian phase; Fixed always runs it */
static void test_ped_skip(void)
{
    printf("\n[2] pedestrian skip: 0 pedestrians waiting -> Adaptive skips WALK\n");
    sim_t sim;
    ctrl_t ctrl;

    /* Run 60 s with zero pedestrian arrivals in Adaptive */
    sim_init(&sim, 1u, SCEN_BALANCED, 0u);
    sim.q_ns = 3; sim.q_ew = 3; sim.q_ped = 0; sim.ped_req = 0;
    ctrl_init(&ctrl, MODE_ADAPTIVE);
    uint32_t adapt_walk = 0u;
    for (uint32_t t = 0; t < 60000u; t += APP_PERIOD_MS) {
        ctrl_step(&ctrl, &sim, APP_PERIOD_MS);
        sim.q_ns = 3; sim.q_ew = 3; sim.q_ped = 0; sim.ped_req = 0;
        if (ctrl_walk(&ctrl) == CTRL_WALK_ON) { adapt_walk++; }
    }
    uint32_t adapt_skips = ctrl.ped_skips;

    sim_init(&sim, 1u, SCEN_BALANCED, 0u);
    sim.q_ns = 3; sim.q_ew = 3; sim.q_ped = 0; sim.ped_req = 0;
    ctrl_init(&ctrl, MODE_FIXED);
    uint32_t fixed_walk = 0u;
    for (uint32_t t = 0; t < 60000u; t += APP_PERIOD_MS) {
        ctrl_step(&ctrl, &sim, APP_PERIOD_MS);
        sim.q_ns = 3; sim.q_ew = 3; sim.q_ped = 0; sim.ped_req = 0;
        if (ctrl_walk(&ctrl) == CTRL_WALK_ON) { fixed_walk++; }
    }

    CHECK(adapt_walk == 0u && adapt_skips > 0u,
          "Adaptive entered PED_WALK %lu times (ped_skips=%lu)",
          (unsigned long)adapt_walk, (unsigned long)adapt_skips);
    CHECK(fixed_walk > 0u,
          "Fixed entered PED_WALK for %lu steps despite 0 pedestrians",
          (unsigned long)fixed_walk);
}

/* [3] Adaptive gap-out switches early when active lane empties */
static void test_gap_out(void)
{
    printf("\n[3] adaptive gap-out: empty N-S switches sooner than Fixed 10 000 ms\n");
    sim_t sim;
    ctrl_t ctrl;
    sim_init(&sim, 1u, SCEN_BALANCED, 0u);
    sim.q_ns = 1; sim.q_ew = 4; sim.q_ped = 0; sim.ped_req = 0;
    ctrl_init(&ctrl, MODE_ADAPTIVE);

    uint32_t ns_green_ms = 0u;
    int seen_ns = 0;
    for (uint32_t t = 0; t < 15000u; t += APP_PERIOD_MS) {
        ctrl_step(&ctrl, &sim, APP_PERIOD_MS);
        if (ctrl.phase == PH_NS_GREEN) {
            seen_ns = 1;
            ns_green_ms += APP_PERIOD_MS;
            /* Simulate the single N-S car clearing at 1500 ms */
            if (ns_green_ms >= 1500u) { sim.q_ns = 0u; }
        } else if (seen_ns) {
            break;
        }
    }
    CHECK(ns_green_ms == CTRL_ADAPT_MIN_GREEN_MS,
          "N-S green terminated at %lu ms (expected %u ms min-green, vs Fixed 10000 ms)",
          (unsigned long)ns_green_ms, CTRL_ADAPT_MIN_GREEN_MS);
}

/* [4] Anti-starvation under continuous N-S saturation */
static void test_anti_starvation(void)
{
    printf("\n[4] anti-starvation: heavy N-S stream still serves waiting E-W\n");
    sim_t sim;
    ctrl_t ctrl;
    sim_init(&sim, 42u, SCEN_BALANCED, 0u);
    sim.q_ns = 10; sim.q_ew = 2;
    ctrl_init(&ctrl, MODE_ADAPTIVE);

    uint32_t ew_served_at = 0u;
    for (uint32_t t = 0; t < 30000u; t += APP_PERIOD_MS) {
        ctrl_step(&ctrl, &sim, APP_PERIOD_MS);
        sim_step(&sim, APP_PERIOD_MS,
                 ctrl.phase == PH_NS_GREEN,
                 ctrl.phase == PH_EW_GREEN,
                 ctrl_walk(&ctrl) == CTRL_WALK_ON);
        /* Keep N-S continuously saturated */
        if (sim.q_ns < 8u) { sim_add_veh_ns(&sim, 2u); }
        if (ctrl.phase == PH_EW_GREEN && ew_served_at == 0u) {
            ew_served_at = t;
        }
    }
    CHECK(ew_served_at > 0u && ew_served_at <= 23000u,
          "E-W received green at %lu ms despite continuous N-S queue (limit 23000 ms)",
          (unsigned long)ew_served_at);
}

/* Helper to run one mode head-to-head on identical seeded traffic */
typedef struct {
    uint32_t avg_all, avg_ns, avg_ew, avg_ped, max_wait, served;
} bench_res_t;

static void run_benchmark(ctrl_mode_t mode, sim_scenario_t scen, uint16_t knob,
                          uint32_t duration_ms, bench_res_t *out)
{
    sim_t sim;
    ctrl_t ctrl;
    sim_init(&sim, 2026u, scen, knob);
    ctrl_init(&ctrl, mode);

    for (uint32_t t = 0; t < duration_ms; t += APP_PERIOD_MS) {
        ctrl_step(&ctrl, &sim, APP_PERIOD_MS);
        sim_step(&sim, APP_PERIOD_MS,
                 ctrl.phase == PH_NS_GREEN,
                 ctrl.phase == PH_EW_GREEN,
                 ctrl_walk(&ctrl) == CTRL_WALK_ON);
    }
    out->avg_all  = sim_avg_all_wait_ms(&sim);
    out->avg_ns   = sim_avg_ns_wait_ms(&sim);
    out->avg_ew   = sim_avg_ew_wait_ms(&sim);
    out->avg_ped  = sim_avg_ped_wait_ms(&sim);
    out->max_wait = sim.max_wait_ms;
    out->served   = sim.served_veh + sim.served_ped;
}

/* [5] Fixed vs Adaptive comparison benchmark */
static void test_fixed_vs_adaptive(void)
{
    printf("\n[5] comparison benchmark: Fixed vs Adaptive over 10 minutes (600 000 ms) per scenario\n");
    const sim_scenario_t scens[] = { SCEN_BALANCED, SCEN_ASYM_NS, SCEN_PED_HEAVY, SCEN_RUSH_PEAK };
    const char *names[] = { "BALANCED  ", "ASYM N-S  ", "PED-HEAVY ", "RUSH-PEAK " };
    for (int i = 0; i < 4; i++) {
        bench_res_t f, a;
        run_benchmark(MODE_FIXED,    scens[i], 500u, 600000u, &f);
        run_benchmark(MODE_ADAPTIVE, scens[i], 500u, 600000u, &a);
        int32_t pct = f.avg_all ? (int32_t)(((int64_t)f.avg_all - (int64_t)a.avg_all) * 100 / (int64_t)f.avg_all) : 0;
        CHECK(a.avg_all < f.avg_all,
              "%s: Fixed=%5lu ms (NS=%5lu EW=%5lu PD=%5lu max=%6lu srv=%3lu) vs "
              "Adapt=%5lu ms (NS=%5lu EW=%5lu PD=%5lu max=%6lu srv=%3lu) -> %ld%% cut",
              names[i],
              (unsigned long)f.avg_all, (unsigned long)f.avg_ns, (unsigned long)f.avg_ew,
              (unsigned long)f.avg_ped, (unsigned long)f.max_wait, (unsigned long)f.served,
              (unsigned long)a.avg_all, (unsigned long)a.avg_ns, (unsigned long)a.avg_ew,
              (unsigned long)a.avg_ped, (unsigned long)a.max_wait, (unsigned long)a.served,
              (long)pct);
    }
}

/* [6] Determinism */
static void test_determinism(void)
{
    printf("\n[6] determinism: same seed + same inputs = identical $TRAF telemetry\n");
    char a[80], b[80];
    for (int run = 0; run < 2; run++) {
        app_init(99);
        rng = 2024u;
        for (int i = 0; i < 15000; i++) {
            pad_t p = pad_random();
            app_step(APP_PERIOD_MS, &p);
        }
        app_telemetry(run ? b : a, sizeof a);
    }
    CHECK(strcmp(a, b) == 0, "run 1 \"%s\" == run 2 \"%s\"", a, b);
}

/* [7] OLED drawing and $TRAF telemetry bounds */
static void test_draw_and_telemetry(void)
{
    printf("\n[7] OLED draw & $TRAF telemetry size check\n");
    app_init(3);
    pad_t p = pad_idle();
    p.pressed = PAD_SEL;
    app_step(APP_PERIOD_MS, &p);
    p = pad_idle();
    for (int i = 0; i < 60; i++) { app_step(APP_PERIOD_MS, &p); }

    oled_clear();
    app_draw();
    int lit = 0;
    for (int y = 0; y < OLED_H; y++) {
        for (int x = 0; x < OLED_W; x++) { lit += oled_get(x, y); }
    }
    i2c_bytes = 0;
    oled_flush();
    CHECK(lit > 100, "intersection OLED drew %d lit pixels (%lu I2C bytes)",
          lit, (unsigned long)i2c_bytes);

    char body[80];
    int longest = 0;
    rng = 99u;
    for (int i = 0; i < 50000; i++) {
        pad_t pr = pad_random();
        app_step(APP_PERIOD_MS, &pr);
        int n = app_telemetry(body, sizeof body);
        if (n > longest) { longest = n; }
    }
    CHECK(longest < (int)sizeof body, "longest $TRAF body %d/80 bytes: \"%s\"", longest, body);
}

/* [8] Health monitor with 5 watched tasks (incl. leds) */
static void test_health(void)
{
    printf("\n[8] health: 5 watched tasks (input, app, leds, display, telem)\n");
    health_t h;
    health_init(&h, 5, 1500, 0);
    uint32_t now;
    int v = -1;
    for (now = 10; now <= 1000; now += 10) {
        health_beat(&h, 0);
        if (now % 20 == 0)  { health_beat(&h, 1); }
        if (now % 50 == 0)  { health_beat(&h, 2); health_beat(&h, 3); }
        if (now % 100 == 0) { health_beat(&h, 4); }
        if (now % 250 == 0) { v = health_check(&h, now); }
    }
    CHECK(v == HEALTH_FEED && h.feeds == 4u, "all 5 beating: verdict %d, %lu feeds",
          v, (unsigned long)h.feeds);

    /* Simulate leds task (index 2) hanging at t = 1000 */
    uint32_t first_starve = 0, force_at = 0;
    for (; now <= 4000 && !force_at; now += 10) {
        health_beat(&h, 0);
        if (now % 20 == 0)  { health_beat(&h, 1); }
        if (now % 50 == 0)  { health_beat(&h, 3); }
        if (now % 100 == 0) { health_beat(&h, 4); }
        if (now % 250 == 0) {
            v = health_check(&h, now);
            if (v == HEALTH_STARVE && !first_starve) { first_starve = now; }
            if (v == HEALTH_FORCE) { force_at = now; }
        }
    }
    CHECK(h.missing == (1u << 2), "missing bitmap 0x%02lX (expected 0x04: leds)",
          (unsigned long)h.missing);
    CHECK(first_starve == 1250u && force_at == 2500u,
          "starved at %lu ms, forced reset at %lu ms",
          (unsigned long)first_starve, (unsigned long)force_at);
}

/* [9] Member 1 simulator validation: rates, queue caps, invariants, 64-bit accumulators */
static void test_sim_validation(void)
{
    printf("\n[9] simulation model: arrival rates, queue overflow, per-axis invariants & 64-bit safety\n");
    sim_t sim;
    uint32_t ns_r, ew_r, ped_r;

    /* RUSH_PEAK rotates dominant demand every 40 s across its 120 s cycle */
    sim_init(&sim, 1u, SCEN_RUSH_PEAK, 500u);
    sim.sim_time_ms = 10000u;  sim_get_rates_mhz(&sim, &ns_r, &ew_r, &ped_r);
    CHECK(ns_r == 460u && ew_r == 100u, "RUSH slot 0 (10s): NS=%lu mHz > EW=%lu mHz",
          (unsigned long)ns_r, (unsigned long)ew_r);
    sim.sim_time_ms = 50000u;  sim_get_rates_mhz(&sim, &ns_r, &ew_r, &ped_r);
    CHECK(ew_r == 460u && ns_r == 100u, "RUSH slot 1 (50s): EW=%lu mHz > NS=%lu mHz",
          (unsigned long)ew_r, (unsigned long)ns_r);
    sim.sim_time_ms = 90000u;  sim_get_rates_mhz(&sim, &ns_r, &ew_r, &ped_r);
    CHECK(ped_r == 180u && ns_r == 210u, "RUSH slot 2 (90s): Ped=%lu mHz surge",
          (unsigned long)ped_r);

    /* Queue capacity & overflow drops */
    sim_init(&sim, 7u, SCEN_BALANCED, 0u);
    sim_add_veh_ns(&sim, 25u);   /* q_ns starts at 2 -> space 18 -> 7 dropped */
    sim_add_ped(&sim, 23u);      /* q_ped starts at 0 -> space 20 -> 3 dropped */
    CHECK(sim.q_ns == SIM_MAX_QUEUE && sim.dropped_ns == 7u &&
          sim.q_ped == SIM_MAX_QUEUE && sim.dropped_ped == 3u,
          "queue cap=%u enforced (dropped_ns=%lu, dropped_ped=%lu)",
          SIM_MAX_QUEUE, (unsigned long)sim.dropped_ns, (unsigned long)sim.dropped_ped);

    /* 1-hour empirical arrival rate & per-axis accounting invariants */
    sim_init(&sim, 123u, SCEN_ASYM_NS, 500u);
    ctrl_t ctrl;
    ctrl_init(&ctrl, MODE_ADAPTIVE);
    for (uint32_t t = 0; t < 3600000u; t += APP_PERIOD_MS) {
        ctrl_step(&ctrl, &sim, APP_PERIOD_MS);
        sim_step(&sim, APP_PERIOD_MS,
                 ctrl.phase == PH_NS_GREEN,
                 ctrl.phase == PH_EW_GREEN,
                 ctrl_walk(&ctrl) == CTRL_WALK_ON);
    }
    /* Expected over 3600 s at 420 / 90 / 45 mHz: ~1512 NS, ~324 EW, ~162 Ped */
    CHECK(sim.arrived_ns > 1300u && sim.arrived_ns < 1750u &&
          sim.arrived_ew > 250u  && sim.arrived_ew < 400u,
          "1h ASYM arrivals: NS=%lu (~1512), EW=%lu (~324), PED=%lu (~162)",
          (unsigned long)sim.arrived_ns, (unsigned long)sim.arrived_ew,
          (unsigned long)sim.arrived_ped);
    CHECK(sim.arrived_ns + sim.arrived_ew == sim.arrived_veh &&
          sim.served_ns  + sim.served_ew  == sim.served_veh &&
          sim.total_ns_wait_ms + sim.total_ew_wait_ms == sim.total_veh_wait_ms,
          "per-axis invariants hold (avg NS=%lu EW=%lu PED=%lu ms)",
          (unsigned long)sim_avg_ns_wait_ms(&sim),
          (unsigned long)sim_avg_ew_wait_ms(&sim),
          (unsigned long)sim_avg_ped_wait_ms(&sim));

    /* 64-bit accumulator overflow guard: push total_ns_wait_ms past UINT32_MAX */
    sim_init(&sim, 1u, SCEN_BALANCED, 0u);
    sim.q_ns = SIM_MAX_QUEUE;
    for (uint32_t i = 0; i < 250000u; i++) {
        /* 250 000 * 1000 ms * 20 cars = 5 000 000 000 > UINT32_MAX (4 294 967 295) */
        sim.total_ns_wait_ms += (uint64_t)sim.q_ns * 1000u;
    }
    CHECK(sim.total_ns_wait_ms == 5000000000ULL &&
          sim.total_ns_wait_ms > (uint64_t)UINT32_MAX,
          "64-bit wait accumulator exceeded UINT32_MAX cleanly (%llu ms)",
          (unsigned long long)sim.total_ns_wait_ms);
}

/* [10] OLED partial repaint: the panel must stay exact while sending less */
static void test_partial_repaint(void)
{
    printf("\n[10] OLED partial repaint over 60 s at 20 frames/s\n");
    app_init(2026);
    pad_t p = pad_idle();
    uint32_t wrong = 0, frames = 1200;
    i2c_bytes = 0;
    for (uint32_t f = 0; f < frames; f++) {
        for (int i = 0; i < 50 / (int)APP_PERIOD_MS + (int)(f & 1u); i++) {
            app_step(APP_PERIOD_MS, &p);          /* 2.5 steps per frame */
        }
        oled_clear();
        app_draw();
        oled_flush_changed();
        for (int pg = 0; pg < OLED_PAGES; pg++) {
            if (memcmp(panel[pg], oled_page(pg), OLED_W) != 0) { wrong++; break; }
        }
    }
    unsigned long per = (unsigned long)(i2c_bytes / frames);
    CHECK(wrong == 0, "panel matched the framebuffer on all %lu frames", (unsigned long)frames);
    CHECK(per < 545u, "average %lu I2C bytes/frame (full repaint: 1088)", per);
}

/* [11] Fixed vs Adaptive sweep: 4 scenarios x 3 demand levels x 5 seeds */
static uint32_t run_wait_ms(uint32_t seed, int scen, int knob, ctrl_mode_t mode)
{
    app_init(seed);
    app_set_scenario((sim_scenario_t)scen);
    app_set_mode(mode);
    pad_t p = pad_idle();
    p.knob = (int16_t)knob;
    for (uint32_t t = 0; t < 600000u; t += APP_PERIOD_MS) { app_step(APP_PERIOD_MS, &p); }
    return sim_avg_all_wait_ms(&app_state()->sim);
}

static void test_sweep(void)
{
    static const uint32_t seeds[] = {1u, 7u, 42u, 2026u, 9001u};
    static const int knobs[] = {200, 500, 800};
    printf("\n[11] sweep: mean wait over 5 seeds, 10 min per run\n");
    for (int s = 0; s < SCEN_COUNT; s++) {
        for (int k = 0; k < 3; k++) {
            uint64_t fix = 0, adp = 0;
            int wins = 0;
            for (int i = 0; i < 5; i++) {
                uint32_t f = run_wait_ms(seeds[i], s, knobs[k], MODE_FIXED);
                uint32_t a = run_wait_ms(seeds[i], s, knobs[k], MODE_ADAPTIVE);
                fix += f; adp += a; wins += a < f;
            }
            char line[96];
            snprintf(line, sizeof line,
                     "%-4s knob %d: Fixed %6lu ms, Adaptive %6lu ms (%3ld%% cut, %d/5 seeds)",
                     sim_scenario_name((sim_scenario_t)s), knobs[k],
                     (unsigned long)(fix / 5u), (unsigned long)(adp / 5u),
                     (long)(100 - (long)(adp * 100u / fix)), wins);
            CHECK(adp < fix, "%s", line);
        }
    }
}

/* [12] Emergency vehicle: quick green, never an unsafe shortcut */
static void test_emergency(void)
{
    printf("\n[12] emergency vehicle: green within 8 s from any moment, both modes\n");
    uint32_t unsafe = 0u, late = 0u, stuck = 0u, cut = 0u, worst = 0u;
    for (uint32_t i = 0; i < 400u; i++) {
        app_init(i + 1u);
        app_set_mode((i & 1u) ? MODE_FIXED : MODE_ADAPTIVE);
        pad_t p = pad_idle();
        for (uint32_t k = 0; k < 50u + i * 7u; k++) { app_step(APP_PERIOD_MS, &p); }
        int ns = (i >> 1) & 1u;
        uint8_t want = ns ? PH_NS_GREEN : PH_EW_GREEN;
        app_emergency(ns);
        uint32_t t = 0u, got = 0u, passed = 0u;
        uint8_t prev = app_state()->ctrl.phase;
        ctrl_walk_t walk = ctrl_walk(&app_state()->ctrl);
        for (; app_state()->ctrl.emergency && t < 30000u; t += APP_PERIOD_MS) {
            app_step(APP_PERIOD_MS, &p);
            uint8_t now = app_state()->ctrl.phase;
            if (!leds_safe(app_led_mask())) { unsafe++; }
            if (now != prev && (now == PH_NS_YELLOW || now == PH_EW_YELLOW) &&
                walk == CTRL_WALK_ON) { cut++; }
            if (now == want) { if (!got) { got = t + 1u; } passed += APP_PERIOD_MS; }
            prev = now;
            walk = ctrl_walk(&app_state()->ctrl);
        }
        if (!got || got > 8000u) { late++; }
        if (got > worst) { worst = got; }
        if (app_state()->ctrl.emergency || passed < CTRL_EMERGENCY_HOLD_MS - 100u) { stuck++; }
    }
    CHECK(unsafe == 0u && cut == 0u, "unsafe LEDs %lu, walks cut to yellow %lu",
          (unsigned long)unsafe, (unsigned long)cut);
    CHECK(late == 0u && stuck == 0u,
          "400 calls: worst wait for green %lu ms, late %lu, short or stuck %lu",
          (unsigned long)worst, (unsigned long)late, (unsigned long)stuck);
}

int main(void)
{
    printf("host verification tests for \"%s\" (Adaptive Traffic Intersection)\n", APP_NAME);
    test_safety_fuzz();
    test_ped_skip();
    test_gap_out();
    test_anti_starvation();
    test_fixed_vs_adaptive();
    test_determinism();
    test_draw_and_telemetry();
    test_health();
    test_sim_validation();
    test_partial_repaint();
    test_sweep();
    test_emergency();
    printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
