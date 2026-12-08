/*
 * ui.c - 128x64 OLED display for the Adaptive Traffic Intersection.
 *
 *   x 0..62  THE MAP                     x 65..127  THE NUMBERS
 *   +----------------------------+       +------------------+
 *   | N-S  |car|  [R]            |       |#### ADAPTIVE ####|  mode (inverted)
 *   |  12  |car|  [Y] N-S light  |       | BUSY N-S         |  scenario
 *   |      |car|  [G]            |       | N-S GO           |  phase
 *   |------ ===  ----------------|       | [=======   ] 12s |  time left
 *   | car car  |   junction      |       | WAIT (sec)       |
 *   |------    -----------+-----|       | FIXED  12.4      |  average wait,
 *   | E-W  [R][Y][G]      | walk |       |#ADAPT   6.7######|  running mode lit
 *   |   3  E-W light      |  2   |       +------------------+
 *   +----------------------------+
 *
 * Map: N-S cars queue on the north arm, E-W cars on the west arm, each beside
 * its own three-lamp signal (lit lamp filled, others a dot).  A stop line is
 * drawn across an approach while it may not go.  Pedestrians wait by the
 * zebra crossing on the south arm, one figure each; their box is inverted
 * during WALK and outlined while someone has pressed the button.
 * Queue lengths are printed as numbers because only 6-7 cars fit on an arm.
 *
 * Pure C: draws into oled.c's RAM framebuffer, so the host test can check it.
 */
#include "oled.h"
#include "ui.h"

/* ---- map geometry ------------------------------------------------------ */
#define ROAD_L   31     /* x of the N-S road's left edge   */
#define ROAD_R   45     /* x of the N-S road's right edge  */
#define ROAD_T   27     /* y of the E-W road's top edge    */
#define ROAD_B   41     /* y of the E-W road's bottom edge */
#define MAP_W    63     /* the map is x 0..62; x 63 is the divider */
#define PANEL_X  65
#define PANEL_W  (OLED_W - PANEL_X)

/* One pedestrian, 3 x 5, one byte per column, LSB at the top. */
static const uint8_t PERSON[3] = { 0x12, 0x0F, 0x12 };
#define PEOPLE_SHOWN 6      /* two rows of three; the count says the rest */

/* Names written for the screen, longer than the shell's short ones. */
static const char *phase_label(uint8_t phase)
{
    switch (phase) {
    case PH_NS_GREEN:   return "N-S GO";
    case PH_NS_YELLOW:  return "N-S SLOW";
    case PH_ALL_RED_NS:
    case PH_ALL_RED_EW: return "ALL RED";
    case PH_EW_GREEN:   return "E-W GO";
    case PH_EW_YELLOW:  return "E-W SLOW";
    case PH_PED_WALK:   return "WALK";
    case PH_PED_CLEAR:  return "PED CLEAR";
    default:            return "SAFE STOP";
    }
}

static const char *scenario_label(uint8_t scen)
{
    switch (scen) {
    case SCEN_BALANCED:  return "BALANCED";
    case SCEN_ASYM_NS:   return "BUSY N-S";
    case SCEN_PED_HEAVY: return "PED HEAVY";
    case SCEN_RUSH_PEAK: return "RUSH HOUR";
    default:             return "?";
    }
}

/* A vertical three-lamp signal head: red on top, green at the bottom.
 * (x, y) is the housing's top-left corner; the housing is 7 x 17.  The lit
 * lamp is a solid disc, a dark one a single dot - at this size a hollow
 * circle looks too much like a filled one. */
static void signal_head(int x, int y, int red, int yellow, int green)
{
    const int lit[3] = { red, yellow, green };
    oled_rect(x, y, 7, 17, OLED_ON);
    for (int i = 0; i < 3; i++) {
        int cy = y + 3 + i * 5;
        if (lit[i]) {
            oled_fill_circle(x + 3, cy, 2, OLED_ON);
        } else {
            oled_pixel(x + 3, cy, OLED_ON);
        }
    }
}

/* "12.4", or "--" for the other mode before it has run; capped at 99.9 s. */
static void print_wait(int x, int y, const char *label, uint32_t ms, int live)
{
    if (ms == 0u && !live) {
        oled_printf(x, y, "%-5s   --", label);
        return;
    }
    if (ms > 99900u) {
        ms = 99900u;
    }
    oled_printf(x, y, "%-5s %2lu.%lu", label,
                (unsigned long)(ms / 1000u), (unsigned long)((ms / 100u) % 10u));
}

static void draw_map(const app_state_t *s, uint8_t leds)
{
    const sim_t *sim = &s->sim;
    const int ns_go = (leds & LED_NS_G) != 0;
    const int ew_go = (leds & LED_EW_G) != 0;

    /* Road edges: four arms meeting at an open junction. */
    oled_vline(ROAD_L, 0, ROAD_T, OLED_ON);                      /* north */
    oled_vline(ROAD_R, 0, ROAD_T, OLED_ON);
    oled_vline(ROAD_L, ROAD_B, OLED_H - ROAD_B, OLED_ON);        /* south */
    oled_vline(ROAD_R, ROAD_B, OLED_H - ROAD_B, OLED_ON);
    oled_hline(0, ROAD_T, ROAD_L + 1, OLED_ON);                  /* west  */
    oled_hline(0, ROAD_B, ROAD_L + 1, OLED_ON);
    oled_hline(ROAD_R, ROAD_T, MAP_W - ROAD_R, OLED_ON);         /* east  */
    oled_hline(ROAD_R, ROAD_B, MAP_W - ROAD_R, OLED_ON);

    /* Stop lines: drawn while that approach must stop. */
    if (!ns_go) {
        oled_hline(ROAD_L + 1, ROAD_T - 2, ROAD_R - ROAD_L - 1, OLED_ON);
    }
    if (!ew_go) {
        oled_vline(ROAD_L - 2, ROAD_T + 1, ROAD_B - ROAD_T - 1, OLED_ON);
    }

    /* N-S queue: cars stacked up the north arm, nearest the junction first. */
    for (int i = 0; i < (int)sim->q_ns; i++) {
        int y = ROAD_T - 6 - i * 4;
        if (y < 0) { break; }
        oled_fill_rect(ROAD_L + 4, y, 7, 3, OLED_ON);
    }
    /* E-W queue: cars stacked out along the west arm. */
    for (int i = 0; i < (int)sim->q_ew; i++) {
        int x = ROAD_L - 6 - i * 4;
        if (x < 0) { break; }
        oled_fill_rect(x, ROAD_T + 4, 3, 7, OLED_ON);
    }

    /* Labels and counts, each in the corner beside its own queue. */
    oled_text(1, 3, "N-S", OLED_ON);
    oled_printf(1, 13, "%2u", (unsigned)sim->q_ns);
    oled_text(1, 45, "E-W", OLED_ON);
    oled_printf(1, 55, "%2u", (unsigned)sim->q_ew);

    /* Each approach's signal, next to its stop line. */
    signal_head(ROAD_R + 3, 9, (leds & LED_NS_R) != 0,
                (leds & LED_NS_Y) != 0, ns_go);
    signal_head(ROAD_L - 9, ROAD_B + 3, (leds & LED_EW_R) != 0,
                (leds & LED_EW_Y) != 0, ew_go);

    /* Zebra crossing on the south arm, where the pedestrians cross. */
    for (int x = ROAD_L + 2; x < ROAD_R; x += 2) {
        oled_vline(x, ROAD_B + 2, 4, OLED_ON);
    }

    /* Pedestrians: one figure per person waiting, and the count.  The box is
     * inverted during WALK and outlined while the button has been pressed. */
    const int px = ROAD_R + 2, py = ROAD_B + 2, pw = MAP_W - px, ph = OLED_H - py;
    int ink = OLED_ON;
    if (s->ctrl.phase == PH_PED_WALK) {
        oled_fill_rect(px, py, pw, ph, OLED_ON);
        ink = OLED_OFF;
    } else if (sim->ped_req) {
        oled_rect(px, py, pw, ph, OLED_ON);
    }
    unsigned n = sim->q_ped > 99u ? 99u : sim->q_ped;
    for (unsigned i = 0; i < n && i < PEOPLE_SHOWN; i++) {
        oled_sprite(px + 2 + (int)(i % 3u) * 5, py + 2 + (int)(i / 3u) * 6,
                    3, 5, PERSON, ink);
    }
    int tx = px + (pw - 12) / 2;
    if (n >= 10u) { oled_char(tx, py + 13, (char)('0' + n / 10u), ink); }
    oled_char(tx + 6, py + 13, (char)('0' + n % 10u), ink);
}

static void draw_panel(const app_state_t *s)
{
    const ctrl_t *c = &s->ctrl;
    const uint32_t avg_ms = sim_avg_all_wait_ms(&s->sim);
    const int adaptive = c->mode == MODE_ADAPTIVE;

    /* Mode, inverted, centred. */
    const char *mode = adaptive ? "ADAPTIVE" : "FIXED";
    int len = 0;
    while (mode[len]) { len++; }
    oled_fill_rect(PANEL_X, 0, PANEL_W, 9, OLED_ON);
    oled_text(PANEL_X + (PANEL_W - len * 6) / 2, 1, mode, OLED_OFF);

    oled_text(PANEL_X + 1, 11, scenario_label(s->sim.scenario), OLED_ON);
    oled_text(PANEL_X + 1, 21, phase_label(c->phase), OLED_ON);

    /* Time left in this phase: a draining bar and whole seconds (rounded up). */
    uint32_t rem = ctrl_remaining_ms(c);
    uint32_t tgt = c->target_ms ? c->target_ms : 1u;
    int fill = (int)((38u * (rem > tgt ? tgt : rem)) / tgt);
    oled_rect(PANEL_X + 1, 31, 40, 6, OLED_ON);
    oled_fill_rect(PANEL_X + 2, 32, fill, 4, OLED_ON);
    oled_printf(OLED_W - 18, 30, "%2lus", (unsigned long)((rem + 999u) / 1000u));

    /* Average wait per mode; the mode running now is inverted and live. */
    oled_text(PANEL_X + 1, 39, "WAIT (sec)", OLED_ON);
    uint32_t fix_ms = adaptive ? s->last_fixed_wait_ms : avg_ms;
    uint32_t adp_ms = adaptive ? avg_ms : s->last_adapt_wait_ms;
    print_wait(PANEL_X + 1, 47, "FIXED", fix_ms, !adaptive);
    print_wait(PANEL_X + 1, 56, "ADAPT", adp_ms, adaptive);
    oled_fill_rect(PANEL_X, adaptive ? 55 : 46, PANEL_W, 9, OLED_XOR);
}

void ui_draw(const app_state_t *s)
{
    uint8_t leds = ctrl_leds(&s->ctrl);
    draw_map(s, leds);
    oled_vline(MAP_W, 0, OLED_H, OLED_ON);
    draw_panel(s);
}
