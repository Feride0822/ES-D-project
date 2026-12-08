/*
 * fast.c - FAST MODE: the traffic project run on the PC, no Wokwi.
 *
 * app.c, sim.c, ctrl.c and ui.c are the board's own, unchanged.  This file
 * stands in for Main.c: a 20 ms loop, and a TCP port that speaks the board's
 * side of the station protocol.  There is no chip, RTOS, LED or watchdog here.
 *
 *   sh fast.sh          builds this, starts it and opens the station
 *
 * macOS / Linux (POSIX sockets).
 */
#define _DEFAULT_SOURCE
#include <arpa/inet.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "app.h"
#include "i2c.h"
#include "kbd.h"
#include "mirror.h"
#include "oled.h"
#include "proto.h"
#include "ui.h"

#define PORT 4001

static int client = -1, quiet;
static kbd_t kbd;

/* THE TWIN: the other timing mode on the same traffic, for the station's
 * side-by-side view.  Fast mode only - the board has one controller. */
static sim_t  twin_sim;
static ctrl_t twin_ctrl;

static void twin_restart(const app_state_t *s)
{
    sim_init(&twin_sim, s->base_seed, (sim_scenario_t)s->sim.scenario, s->sim.demand_knob);
    ctrl_init(&twin_ctrl, s->ctrl.mode == MODE_FIXED ? MODE_ADAPTIVE : MODE_FIXED);
}

static void twin_step(const app_state_t *s)
{
    static uint32_t last_time;
    static uint8_t mode, scen;
    if (s->time_ms <= last_time || s->ctrl.mode != mode || s->sim.scenario != scen) {
        twin_restart(s);                 /* the real one restarted: so do we */
        for (uint32_t t = APP_PERIOD_MS; t < s->time_ms; t += APP_PERIOD_MS) {
            ctrl_step(&twin_ctrl, &twin_sim, APP_PERIOD_MS);
            sim_step(&twin_sim, APP_PERIOD_MS, twin_ctrl.phase == PH_NS_GREEN,
                     twin_ctrl.phase == PH_EW_GREEN, ctrl_walk(&twin_ctrl) == CTRL_WALK_ON);
        }
    }
    last_time = s->time_ms;
    mode = s->ctrl.mode;
    scen = s->sim.scenario;
    if (s->time_ms == 0u) { return; }
    twin_sim.demand_knob = s->sim.demand_knob;
    ctrl_step(&twin_ctrl, &twin_sim, APP_PERIOD_MS);
    sim_step(&twin_sim, APP_PERIOD_MS, twin_ctrl.phase == PH_NS_GREEN,
             twin_ctrl.phase == PH_EW_GREEN, ctrl_walk(&twin_ctrl) == CTRL_WALK_ON);
    /* Cars and people added by hand on the real one arrive here too. */
    uint32_t ns = s->sim.arrived_ns + s->sim.dropped_ns;
    uint32_t ew = s->sim.arrived_ew + s->sim.dropped_ew;
    uint32_t ped = s->sim.arrived_ped + s->sim.dropped_ped;
    uint32_t have = twin_sim.arrived_ns + twin_sim.dropped_ns;
    if (ns > have) { sim_add_veh_ns(&twin_sim, (uint8_t)(ns - have)); }
    have = twin_sim.arrived_ew + twin_sim.dropped_ew;
    if (ew > have) { sim_add_veh_ew(&twin_sim, (uint8_t)(ew - have)); }
    have = twin_sim.arrived_ped + twin_sim.dropped_ped;
    if (ped > have) { sim_add_ped(&twin_sim, (uint8_t)(ped - have)); }
}

static void emergency(int north_south)
{
    app_emergency(north_south);
    ctrl_emergency(&twin_ctrl, north_south);
}

/* There is no display: oled.c only fills its picture, which mirror.c copies. */
int i2c_write_read(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
    (void)addr; (void)w; (void)wn; (void)r; (void)rn;
    return 0;
}

void app_sound(uint32_t hz, uint32_t ms) { (void)hz; (void)ms; }

static uint32_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)(t.tv_sec * 1000 + t.tv_nsec / 1000000);
}

static void put(const char *s, size_t n)
{
    if (client >= 0 && write(client, s, n) != (ssize_t)n) { close(client); client = -1; }
}

static void say(const char *s) { put(s, strlen(s)); }

static void send_body(const char *body)
{
    char out[128];
    int n = snprintf(out, sizeof out, "$%s*%02X\r\n", body,
                     (unsigned)proto_checksum(body, strlen(body)));
    put(out, (size_t)n);
}

/* The index of word in list, or -1. */
static int pick(const char *word, const char *const *list, int count)
{
    for (int i = 0; i < count; i++) {
        if (strcmp(word, list[i]) == 0) { return i; }
    }
    return -1;
}

static void command(const char *line)
{
    static const char *const modes[] = {"fixed", "adaptive"};
    static const char *const scens[] = {"bal", "asym", "ped", "rush"};
    static const char *const kinds[] = {"ns", "ew", "ped"};
    char verb[12] = "", arg[12] = "";
    int i;

    if (line[0] == '$') {
        if (kbd_is_key(line)) { kbd_frame(&kbd, line, now_ms()); }
        else                  { mirror_frame(line, now_ms()); }
        return;
    }
    if (sscanf(line, "%11s %11s", verb, arg) < 1) { return; }
    if (!strcmp(verb, "mode") && (i = pick(arg, modes, 2)) >= 0) {
        app_set_mode(i ? MODE_ADAPTIVE : MODE_FIXED);
    } else if (!strcmp(verb, "scen") && (i = pick(arg, scens, 4)) >= 0) {
        app_set_scenario((sim_scenario_t)i);
    } else if (!strcmp(verb, "spawn") && (i = pick(arg, kinds, 3)) >= 0) {
        app_spawn(i == 0 ? 2 : 0, i == 1 ? 2 : 0, i == 2 ? 1 : 0);
    } else if (!strcmp(verb, "emergency") && (i = pick(arg, kinds, 2)) >= 0) {
        emergency(i == 0);
    } else if (!strcmp(verb, "quiet")) {
        quiet = 1;
    } else if (!strcmp(verb, "loud")) {
        quiet = 0;
    } else {
        say("fast mode commands: mode fixed|adaptive, scen bal|asym|ped|rush, "
            "spawn ns|ew|ped, emergency ns|ew, quiet, loud\r\n");
    }
}

int main(void)
{
    signal(SIGPIPE, SIG_IGN);
    int server = socket(AF_INET, SOCK_STREAM, 0), yes = 1;
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
    struct sockaddr_in at = {.sin_family = AF_INET, .sin_port = htons(PORT)};
    at.sin_addr.s_addr = htonl(INADDR_LOOPBACK);        /* this PC only */
    if (bind(server, (struct sockaddr *)&at, sizeof at) || listen(server, 1)) {
        perror("fast mode: port 4001");
        return 1;
    }
    printf("fast mode: listening on localhost:%d\n", PORT);
    fflush(stdout);

    kbd_init(&kbd);
    app_init(0);
    char line[128];
    size_t len = 0;
    uint32_t next = now_ms(), steps = 0;

    for (;;) {
        fd_set set;
        FD_ZERO(&set);
        FD_SET(server, &set);
        if (client >= 0) { FD_SET(client, &set); }
        int32_t wait = (int32_t)(next - now_ms());
        struct timeval tv = {0, wait > 0 ? wait * 1000 : 0};
        int ready = select((client > server ? client : server) + 1, &set, 0, 0, &tv);

        if (ready > 0 && client >= 0 && FD_ISSET(client, &set)) {
            char in[256];
            ssize_t n = read(client, in, sizeof in);
            if (n <= 0) { close(client); client = -1; }
            for (ssize_t i = 0; i < n; i++) {
                if (in[i] == '\r' || in[i] == '\n') {
                    line[len] = 0;
                    if (len) { command(line); }
                    len = 0;
                } else if (len < sizeof line - 1) {
                    line[len++] = in[i];
                }
            }
        }
        if (ready > 0 && FD_ISSET(server, &set)) {
            if (client >= 0) { close(client); }
            client = accept(server, 0, 0);
            len = 0;
        }
        if ((int32_t)(now_ms() - next) < 0) { continue; }
        next += APP_PERIOD_MS;
        if ((int32_t)(now_ms() - next) > 200) { next = now_ms(); }   /* PC slept */

        pad_t pad = {.knob = 500, .adc_ok = 1};
        kbd_apply(&kbd, &pad, now_ms());
        app_step(APP_PERIOD_MS, &pad);
        twin_step(app_state());

        steps++;
        if (steps % 5u == 0u && !quiet) {                  /* 10 Hz, as the board */
            char body[100];
            app_telemetry(body, sizeof body);
            send_body(body);
            snprintf(body, sizeof body, "TWIN,%u,%u,%u,%u,%u,%u,%u,%lu,%u",
                     twin_ctrl.mode, twin_ctrl.phase, twin_sim.q_ns, twin_sim.q_ew,
                     twin_sim.q_ped, twin_sim.q_ped_ns, (unsigned)ctrl_walk(&twin_ctrl),
                     (unsigned long)sim_avg_all_wait_ms(&twin_sim), twin_ctrl.emergency);
            send_body(body);
        }
        if (steps % 50u == 0u) { send_body("FAST,1"); }    /* say it is not a board */

        oled_clear();                                      /* the board's screen */
        ui_draw(app_state());
        char frame[MIRROR_FRAME_MAX];
        for (int i = 0; i < 2; i++) {
            size_t n = mirror_next(frame, sizeof frame, now_ms());
            if (!n) { break; }
            put(frame, n);
        }
    }
}
