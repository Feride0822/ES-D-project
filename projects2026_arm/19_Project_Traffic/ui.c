/*
 * ui.c - 128x64 OLED display for the Adaptive Traffic Intersection.
 *
 * Left half (x 0..63): intersection schematic with signal states & queue bars.
 * Right half (x 66..127): phase timer, live queue counts, and Fixed vs Adaptive
 * average waiting-time comparison.
 */
#include "oled.h"
#include "ui.h"

static char signal_char(uint8_t mask, uint8_t r_bit, uint8_t y_bit, uint8_t g_bit)
{
    if (mask & g_bit) { return 'G'; }
    if (mask & y_bit) { return 'Y'; }
    if (mask & r_bit) { return 'R'; }
    return '-';
}

void ui_draw(const app_state_t *s)
{
    uint32_t avg_ms = sim_avg_all_wait_ms(&s->sim);
    uint32_t rem_ds = ctrl_remaining_ms(&s->ctrl) / 100u;
    uint8_t  leds   = ctrl_leds(&s->ctrl);

    /* Top HUD (y = 0..7) */
    oled_printf(0, 0, "%-5s %-4s W:%2lu.%lus",
                ctrl_mode_name((ctrl_mode_t)s->ctrl.mode),
                sim_scenario_name((sim_scenario_t)s->sim.scenario),
                (unsigned long)(avg_ms / 1000u),
                (unsigned long)((avg_ms / 100u) % 10u));
    oled_hline(0, 9, OLED_W, OLED_ON);
    oled_vline(63, 9, OLED_H - 9, OLED_ON);

    /* Left pane: 4-way intersection schematic centered around (31, 37) */
    const int cx = 31, cy = 37;
    oled_vline(cx - 7, 11, cy - 18, OLED_ON);
    oled_vline(cx + 7, 11, cy - 18, OLED_ON);
    oled_vline(cx - 7, cy + 8, OLED_H - (cy + 9), OLED_ON);
    oled_vline(cx + 7, cy + 8, OLED_H - (cy + 9), OLED_ON);

    oled_hline(2, cy - 7, cx - 9, OLED_ON);
    oled_hline(2, cy + 7, cx - 9, OLED_ON);
    oled_hline(cx + 8, cy - 7, 54 - (cx + 8), OLED_ON);
    oled_hline(cx + 8, cy + 7, 54 - (cx + 8), OLED_ON);

    /* Signal letters inside the intersection approaches */
    char ns_c = signal_char(leds, LED_NS_R, LED_NS_Y, LED_NS_G);
    char ew_c = signal_char(leds, LED_EW_R, LED_EW_Y, LED_EW_G);
    oled_char(cx - 2, 13, ns_c, OLED_ON);
    oled_char(5, cy - 3, ew_c, OLED_ON);

    /* N-S vehicle queue bars (top approach, up to 5 blocks) */
    uint8_t n_vis = s->sim.q_ns > 5u ? 5u : s->sim.q_ns;
    for (uint8_t i = 0; i < n_vis; i++) {
        oled_fill_rect(cx - 4, 22 + (int)i * 3, 8, 2, OLED_ON);
    }

    /* E-W vehicle queue bars (right approach, up to 5 blocks) */
    uint8_t e_vis = s->sim.q_ew > 5u ? 5u : s->sim.q_ew;
    for (uint8_t i = 0; i < e_vis; i++) {
        oled_fill_rect(41 + (int)i * 3, cy - 4, 2, 8, OLED_ON);
    }

    /* Pedestrian box bottom-left */
    if (s->ctrl.phase == PH_PED_WALK) {
        oled_fill_rect(2, 52, 18, 9, OLED_ON);
        oled_text(4, 53, "WLK", OLED_OFF);
    } else if (s->sim.ped_req) {
        oled_rect(2, 52, 18, 9, OLED_ON);
        oled_text(4, 53, "PED", OLED_ON);
    }

    /* Right pane: live metrics & Fixed vs Adaptive comparison */
    oled_printf(66, 11, "%s %2lu.%lus",
                ctrl_phase_name((ctrl_phase_t)s->ctrl.phase),
                (unsigned long)(rem_ds / 10u),
                (unsigned long)(rem_ds % 10u));
    oled_printf(66, 20, "NS:%2u EW:%2u", (unsigned)s->sim.q_ns, (unsigned)s->sim.q_ew);
    oled_printf(66, 29, "PD:%2u %s", (unsigned)s->sim.q_ped,
                s->ctrl.phase == PH_PED_WALK ? "WLK" : (s->sim.ped_req ? "REQ" : " - "));
    oled_printf(66, 38, "SRV:%5lu",
                (unsigned long)(s->sim.served_veh + s->sim.served_ped));

    uint32_t fix_ms = (s->ctrl.mode == MODE_FIXED) ? avg_ms : s->last_fixed_wait_ms;
    uint32_t adp_ms = (s->ctrl.mode == MODE_ADAPTIVE) ? avg_ms : s->last_adapt_wait_ms;
    oled_printf(66, 47, "FIX:%2lu.%lus",
                (unsigned long)(fix_ms / 1000u), (unsigned long)((fix_ms / 100u) % 10u));
    oled_printf(66, 56, "ADP:%2lu.%lus",
                (unsigned long)(adp_ms / 1000u), (unsigned long)((adp_ms / 100u) % 10u));
}
