#include <stdio.h>
#include <string.h>
#include "app.h"
#include "leds.h"
#include "ui.h"

static unsigned checks;
static unsigned failures;
static unsigned sounds;

void app_sound(uint32_t hz, uint32_t duration_ms)
{
    (void)hz;
    (void)duration_ms;
    sounds++;
}

#define CHECK(condition, ...) do {                                      \
    int ok_ = (condition);                                              \
    checks++;                                                           \
    printf("  %s  ", ok_ ? "PASS" : "FAIL");                           \
    printf(__VA_ARGS__);                                                \
    putchar('\n');                                                      \
    if (!ok_) { failures++; }                                           \
} while (0)

static int safe_mask(uint8_t mask)
{
    int ns_go = (mask & (LED_NS_G | LED_NS_Y)) != 0u;
    int ew_go = (mask & (LED_EW_G | LED_EW_Y)) != 0u;
    int ped_go = (mask & LED_PED_G) != 0u;
    int one_green = ((mask & LED_NS_G) != 0u) != ((mask & LED_EW_G) != 0u);
    return !(ns_go && ew_go) &&
           !(ped_go && (!one_green || (mask & (LED_NS_Y | LED_EW_Y))));
}

static void advance(ctrl_t *ctrl, sim_t *sim, uint32_t ms)
{
    while (ms > 0u) {
        uint32_t dt = ms > APP_PERIOD_MS ? APP_PERIOD_MS : ms;
        ctrl_step(ctrl, sim, dt);
        ms -= dt;
    }
}

static void test_initial_safe_and_bad_phase(void)
{
    ctrl_t ctrl;
    sim_t sim;
    sim_init(&sim, 1u, SCEN_BALANCED, 500u);
    ctrl_init(&ctrl, MODE_ADAPTIVE);
    CHECK(ctrl.phase == PH_ALL_RED_EW && ctrl_leds(&ctrl) == LED_SAFE_ALL_RED,
          "startup begins with all-red clearance");
    ctrl.phase = 255u;
    ctrl_step(&ctrl, &sim, APP_PERIOD_MS);
    CHECK(ctrl.phase == PH_ALL_RED_EW && ctrl_leds(&ctrl) == LED_SAFE_ALL_RED,
          "corrupt phase recovers to all-red");
}

static void test_fixed_clearance(void)
{
    ctrl_t ctrl;
    sim_t sim;
    sim_init(&sim, 2u, SCEN_BALANCED, 500u);
    ctrl_init(&ctrl, MODE_FIXED);
    advance(&ctrl, &sim, CTRL_ALL_RED_MS);
    CHECK(ctrl.phase == PH_NS_GREEN && ctrl_walk(&ctrl) == CTRL_WALK_ON,
          "fixed mode starts N-S with the walk beside it");
    advance(&ctrl, &sim, CTRL_FIXED_GREEN_MS);
    CHECK(ctrl.phase == PH_NS_YELLOW, "fixed green ends in yellow");
    advance(&ctrl, &sim, CTRL_YELLOW_MS - APP_PERIOD_MS);
    CHECK(ctrl.phase == PH_NS_YELLOW, "yellow lasts its full interval");
    advance(&ctrl, &sim, APP_PERIOD_MS);
    CHECK(ctrl.phase == PH_ALL_RED_NS, "yellow is followed by all-red");
    advance(&ctrl, &sim, CTRL_ALL_RED_MS);
    CHECK(ctrl.phase == PH_EW_GREEN, "opposing green waits for all-red");
}

static void test_adaptive_gap_out(void)
{
    ctrl_t ctrl;
    sim_t sim;
    sim_init(&sim, 3u, SCEN_BALANCED, 500u);
    sim.q_ns = 10u;
    sim.q_ew = 4u;
    ctrl_init(&ctrl, MODE_ADAPTIVE);
    advance(&ctrl, &sim, CTRL_ALL_RED_MS);
    CHECK(ctrl.phase == PH_NS_GREEN, "adaptive starts with queued N-S traffic");
    advance(&ctrl, &sim, 1500u);
    sim.q_ns = 0u;
    advance(&ctrl, &sim, CTRL_ADAPT_MIN_GREEN_MS - 1500u - APP_PERIOD_MS);
    CHECK(ctrl.phase == PH_NS_GREEN, "minimum green is not shortened");
    advance(&ctrl, &sim, APP_PERIOD_MS);
    CHECK(ctrl.phase == PH_NS_YELLOW && ctrl.gap_outs == 1u,
          "empty approach gaps out at minimum green");
}

static void test_adaptive_starvation_and_pedestrian(void)
{
    ctrl_t ctrl;
    sim_t sim;
    sim_init(&sim, 4u, SCEN_BALANCED, 500u);
    sim.q_ns = 10u;
    sim.q_ew = 2u;
    ctrl_init(&ctrl, MODE_ADAPTIVE);
    advance(&ctrl, &sim, CTRL_ALL_RED_MS);
    advance(&ctrl, &sim, CTRL_ADAPT_MAX_GREEN_MS);
    CHECK(ctrl.phase == PH_NS_YELLOW, "saturated green is capped at the maximum green");
    advance(&ctrl, &sim, CTRL_YELLOW_MS + CTRL_ALL_RED_MS);
    CHECK(ctrl.phase == PH_EW_GREEN, "opposing queue gets green after clearance");

    sim_init(&sim, 5u, SCEN_BALANCED, 500u);
    sim.q_ns = 5u;
    sim.q_ew = 5u;
    ctrl_init(&ctrl, MODE_ADAPTIVE);
    advance(&ctrl, &sim, CTRL_ALL_RED_MS);
    sim.q_ped = 1u;
    sim.q_ped_ns = 0u;
    sim.ped_req = 1u;
    sim.age_ped_ms = CTRL_ADAPT_STARVE_MS;
    advance(&ctrl, &sim, CTRL_ADAPT_STARVE_GREEN_MS);
    CHECK(ctrl.phase == PH_NS_YELLOW, "aged pedestrian demand ends vehicle green");
    advance(&ctrl, &sim, CTRL_YELLOW_MS);
    CHECK(ctrl.phase == PH_ALL_RED_NS, "yellow is followed by all-red before the other green");
    advance(&ctrl, &sim, CTRL_ALL_RED_MS);
    CHECK(ctrl.phase == PH_EW_GREEN && ctrl_walk(&ctrl) == CTRL_WALK_ON,
          "waiting pedestrians walk with the very next green beside them");
}

static void test_adaptive_skips_empty_walk(void)
{
    ctrl_t ctrl;
    sim_t sim;
    uint32_t walk_steps = 0u;
    sim_init(&sim, 9u, SCEN_BALANCED, 500u);
    sim.q_ns = 10u;
    sim.q_ew = 10u;
    ctrl_init(&ctrl, MODE_ADAPTIVE);
    for (uint32_t t = 0u; t < 46000u; t += APP_PERIOD_MS) {
        ctrl_step(&ctrl, &sim, APP_PERIOD_MS);
        walk_steps += ctrl_walk(&ctrl) == CTRL_WALK_ON;
    }
    CHECK(walk_steps == 0u && ctrl.ped_skips > 0u,
    "adaptive mode gives no walk when nobody waits");
}

static void test_led_invariant_fuzz(void)
{
    ctrl_t ctrl;
    sim_t sim;
    uint32_t rng = 0x6d2b79f5u;
    uint32_t bad = 0u;
    sim_init(&sim, 6u, SCEN_BALANCED, 500u);
    ctrl_init(&ctrl, MODE_ADAPTIVE);
    for (uint32_t i = 0; i < 180000u; i++) {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        sim.q_ns = (uint8_t)(rng % (SIM_MAX_QUEUE + 1u));
        sim.q_ew = (uint8_t)((rng >> 7) % (SIM_MAX_QUEUE + 1u));
        sim.q_ped = (uint8_t)((rng >> 13) % (SIM_MAX_QUEUE + 1u));
        sim.ped_req = sim.q_ped != 0u;
        sim.age_ns_ms = (rng & 0x10000u) ? CTRL_ADAPT_STARVE_MS : 0u;
        sim.age_ew_ms = (rng & 0x20000u) ? CTRL_ADAPT_STARVE_MS : 0u;
        sim.age_ped_ms = (rng & 0x40000u) ? CTRL_ADAPT_STARVE_MS : 0u;
        ctrl_step(&ctrl, &sim, APP_PERIOD_MS);
        bad += (uint32_t)!safe_mask(ctrl_leds(&ctrl));
    }
    CHECK(bad == 0u, "no conflicting green/yellow/walk outputs in 180000 steps");
}

static void test_mode_baselines_and_controls(void)
{
    app_init(77u);
    pad_t pad;
    memset(&pad, 0, sizeof pad);
    pad.adc_ok = 1u;
    pad.knob = 800;
    app_step(APP_PERIOD_MS, &pad);
    app_set_scenario(SCEN_ASYM_NS);
    for (int i = 0; i < 10; i++) {
        app_step(APP_PERIOD_MS, &pad);
    }
    uint32_t adaptive_wait = sim_avg_all_wait_ms(&app_state()->sim);
    app_set_mode(MODE_FIXED);
    CHECK(app_state()->last_adapt_wait_ms == adaptive_wait &&
          app_state()->ctrl.mode == MODE_FIXED,
          "mode switch stores outgoing result and resets to Fixed");
    CHECK(app_state()->sim.scenario == SCEN_ASYM_NS &&
          app_state()->sim.demand_knob == 800u &&
          app_state()->sim.rng == 77u,
          "mode switch replays same seed, scenario, and demand");
    app_step(APP_PERIOD_MS, &pad);
    uint32_t fixed_wait = sim_avg_all_wait_ms(&app_state()->sim);
    app_set_mode(MODE_ADAPTIVE);
    CHECK(app_state()->last_fixed_wait_ms == fixed_wait &&
          app_state()->ctrl.mode == MODE_ADAPTIVE,
          "returning to Adaptive preserves the Fixed baseline");

    pad.pressed = PAD_A;
    app_step(APP_PERIOD_MS, &pad);
    CHECK(app_state()->ctrl.mode == MODE_FIXED,
          "button A toggles control mode");
    pad.pressed = 0u;
    pad.y = 90;
    app_step(APP_PERIOD_MS, &pad);
    uint8_t ns_queue = app_state()->sim.q_ns;
    app_step(APP_PERIOD_MS, &pad);
    CHECK(app_state()->sim.q_ns == ns_queue,
          "holding joystick up spawns once, not once per tick");
    pad.y = 0;
    app_step(APP_PERIOD_MS, &pad);
    pad.y = 90;
    app_step(APP_PERIOD_MS, &pad);
    CHECK(app_state()->sim.q_ns > ns_queue,
          "releasing and pressing joystick up spawns again");
}

static void test_telemetry_and_draw(void)
{
    char body[80];
    app_init(8u);
    CHECK(app_telemetry(body, sizeof body) > 0 &&
          strncmp(body, "TRAF,", 5u) == 0,
          "telemetry starts with TRAF and fits the 80-byte frame buffer");
    CHECK(app_telemetry(body, 0u) == 0,
          "zero-capacity telemetry is handled safely");
    ui_test_reset();
    app_draw();
    CHECK(ui_test_draw_count() == 1u,
          "application drawing delegates to the UI module");
}

int main(void)
{
    test_initial_safe_and_bad_phase();
    test_fixed_clearance();
    test_adaptive_gap_out();
    test_adaptive_starvation_and_pedestrian();
    test_adaptive_skips_empty_walk();
    test_led_invariant_fuzz();
    test_mode_baselines_and_controls();
    test_telemetry_and_draw();
    printf("\n%u checks, %u failed\n", checks, failures);
    return failures == 0u ? 0 : 1;
}
