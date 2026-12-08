/*
 * shell.c - Diagnostics & Traffic Intersection CLI shell.
 */
#include <stdio.h>
#include <string.h>
#include "stm32c031xx.h"
#include "os.h"
#include "uart.h"
#include "i2c.h"
#include "oled.h"
#include "wdog.h"
#include "kbd.h"
#include "mirror.h"
#include "app.h"
#include "sys.h"

static uint32_t prev_ticks[OS_MAX_TASKS], prev_now;

static void cmd_stats(void)
{
    uint32_t now = os_ticks(), span = now - prev_now;
    if (span == 0u) { span = 1u; }
    say("over the last %lu ms:\n", (unsigned long)span);
    say("task     pri  cpu%%   stack used/size   period  runs  resp avg/max us  late  over\n");
    for (uint32_t i = 0; i < os_task_count(); i++) {
        os_task_t *t = os_task(i);
        uint32_t pm = (t->ticks - prev_ticks[i]) * 1000u / span;
        prev_ticks[i] = t->ticks;
        const prof_t *p = 0;
        for (uint32_t k = 0; k < T_WATCHED; k++) {
            if (strcmp(prof[k].name, t->name) == 0) { p = &prof[k]; }
        }
        if (p && p->runs) {
            say("%-8s %3u %3lu.%lu %5lu/%-5lu words %4lu ms %5lu %6lu/%-6u %4u ms %4lu\n",
                t->name, (unsigned)t->base_prio, (unsigned long)(pm / 10u), (unsigned long)(pm % 10u),
                (unsigned long)os_stack_used(t), (unsigned long)t->stack_words,
                (unsigned long)p->period_ms, (unsigned long)p->runs,
                (unsigned long)(p->resp_sum_us / p->runs), (unsigned)p->resp_max_us,
                (unsigned)p->late_max_ms, (unsigned long)p->overruns);
        } else {
            say("%-8s %3u %3lu.%lu %5lu/%-5lu words\n",
                t->name, (unsigned)t->base_prio, (unsigned long)(pm / 10u), (unsigned long)(pm % 10u),
                (unsigned long)os_stack_used(t), (unsigned long)t->stack_words);
        }
    }
    const volatile uart_stats_t *u = uart_stats();
    say("switches %lu, i2c errors %lu, oled %lu bytes in %lu flushes, uart tx waits %lu, rx dropped %lu\n",
        (unsigned long)os_switches(), (unsigned long)i2c_errors,
        (unsigned long)oled_bytes_sent(), (unsigned long)oled_flushes(),
        (unsigned long)u->tx_waits, (unsigned long)u->rx_dropped);
    for (uint32_t k = 0; k < T_WATCHED; k++) { prof_request_clear(&prof[k]); }
    prev_now = now;
}

static void cmd_health(void)
{
    say("heartbeats:");
    for (uint32_t k = 0; k < T_WATCHED; k++) {
        say(" %s=%lu", prof[k].name, (unsigned long)health.beats[k]);
    }
    say("\nwatchdog fed %lu times, %lu checks starved, missing now 0x%02lX\n",
        (unsigned long)health.feeds, (unsigned long)health.starved_checks,
        (unsigned long)health.missing);
    say("last reset: %s (CSR2 0x%08lX)\n", wdog_reset_cause(boot_flags),
        (unsigned long)boot_flags);
}

static void cmd_scan(void)
{
    char line[96];
    int n = snprintf(line, sizeof line, "I2C:");
    for (uint8_t a = 0x08; a <= 0x77; a++) {
        os_mutex_lock(&bus_lock);
        int rc = i2c_probe(a);
        os_mutex_unlock(&bus_lock);
        if (rc == I2C_OK && n < (int)sizeof line - 6) {
            n += snprintf(line + n, sizeof line - (size_t)n, " 0x%02X", a);
        } else if (rc == I2C_TIMEOUT) {
            say("I2C: timeout at 0x%02X - bus stuck?\n", a);
            return;
        }
    }
    say("%s%s\n", line, n == 4 ? " nothing answered" : "");
}

static void cmd_cmp(void)
{
    os_mutex_lock(&app_lock);
    const app_state_t *s = app_state();
    uint32_t avg = sim_avg_all_wait_ms(&s->sim);
    uint32_t fix = (s->ctrl.mode == MODE_FIXED) ? avg : s->last_fixed_wait_ms;
    uint32_t adp = (s->ctrl.mode == MODE_ADAPTIVE) ? avg : s->last_adapt_wait_ms;
    say("traffic: mode=%s scen=%s phase=%s q=(NS:%u EW:%u PED:%u) served=%lu avg=%lu ms max=%lu ms\n",
        ctrl_mode_name((ctrl_mode_t)s->ctrl.mode),
        sim_scenario_name((sim_scenario_t)s->sim.scenario),
        ctrl_phase_name((ctrl_phase_t)s->ctrl.phase),
        (unsigned)s->sim.q_ns, (unsigned)s->sim.q_ew, (unsigned)s->sim.q_ped,
        (unsigned long)(s->sim.served_veh + s->sim.served_ped),
        (unsigned long)avg, (unsigned long)s->sim.max_wait_ms);
    say("compare: FIXED=%lu ms  ADAPT=%lu ms  (ped_skips=%lu, gap_outs=%lu)\n",
        (unsigned long)fix, (unsigned long)adp,
        (unsigned long)s->ctrl.ped_skips, (unsigned long)s->ctrl.gap_outs);
    say("axes avg: NS=%lu ms  EW=%lu ms  PED=%lu ms  |  drops=(%lu,%lu,%lu)\n",
        (unsigned long)sim_avg_ns_wait_ms(&s->sim),
        (unsigned long)sim_avg_ew_wait_ms(&s->sim),
        (unsigned long)sim_avg_ped_wait_ms(&s->sim),
        (unsigned long)s->sim.dropped_ns,
        (unsigned long)s->sim.dropped_ew,
        (unsigned long)s->sim.dropped_ped);
    os_mutex_unlock(&app_lock);
}

static int inject(volatile uint32_t *mask, const char *name, const char *what)
{
    for (uint32_t k = 0; k < T_WATCHED; k++) {
        if (strcmp(prof[k].name, name) == 0) {
            say("%s: %s - watch `health`, LD4 and the screen\n", what, name);
            *mask |= 1u << k;
            return 1;
        }
    }
    say("tasks: input app leds display telem\n");
    return 0;
}

void print_keys(void) { say("%s", KEYS_HELP); }

static int station_frame(const char *line)
{
    if (kbd_is_key(line)) {
        os_mutex_lock(&kbd_lock);
        int cmd = kbd_frame(&kbd, line, os_ticks());
        os_mutex_unlock(&kbd_lock);
        if (cmd == KBD_HELP) { print_keys(); }
        return 1;
    }
    os_mutex_lock(&mirror_lock);
    int m = mirror_frame(line, os_ticks());
    os_mutex_unlock(&mirror_lock);
    return m;
}

void task_shell(void *arg)
{
    (void)arg;
    char line[32];
    uint32_t n = 0;
    for (;;) {
        char c = (char)uart_getc();
        if (c != '\r' && c != '\n') { if (n < sizeof line - 1u) { line[n++] = c; } continue; }
        if (n == 0) { continue; }
        line[n] = '\0';
        n = 0;
        if (line[0] == '$' && station_frame(line)) { continue; }

        if      (strcmp(line, "stats")  == 0) { cmd_stats(); }
        else if (strcmp(line, "health") == 0) { cmd_health(); }
        else if (strcmp(line, "scan")   == 0) { cmd_scan(); }
        else if (strcmp(line, "cmp")    == 0) { cmd_cmp(); }
        else if (strcmp(line, "mode fixed") == 0) {
            os_mutex_lock(&app_lock); app_set_mode(MODE_FIXED); os_mutex_unlock(&app_lock);
            say("mode: FIXED\n");
        }
        else if (strcmp(line, "mode adaptive") == 0) {
            os_mutex_lock(&app_lock); app_set_mode(MODE_ADAPTIVE); os_mutex_unlock(&app_lock);
            say("mode: ADAPTIVE\n");
        }
        else if (strcmp(line, "scen bal") == 0) {
            os_mutex_lock(&app_lock); app_set_scenario(SCEN_BALANCED); os_mutex_unlock(&app_lock);
            say("scenario: BALANCED\n");
        }
        else if (strcmp(line, "scen asym") == 0) {
            os_mutex_lock(&app_lock); app_set_scenario(SCEN_ASYM_NS); os_mutex_unlock(&app_lock);
            say("scenario: ASYMMETRIC N-S\n");
        }
        else if (strcmp(line, "scen ped") == 0) {
            os_mutex_lock(&app_lock); app_set_scenario(SCEN_PED_HEAVY); os_mutex_unlock(&app_lock);
            say("scenario: PEDESTRIAN HEAVY\n");
        }
        else if (strcmp(line, "scen rush") == 0) {
            os_mutex_lock(&app_lock); app_set_scenario(SCEN_RUSH_PEAK); os_mutex_unlock(&app_lock);
            say("scenario: RUSH PEAK (120s cycle)\n");
        }
        else if (strcmp(line, "emergency ns") == 0 || strcmp(line, "emergency ew") == 0) {
            os_mutex_lock(&app_lock); app_emergency(line[10] == 'n'); os_mutex_unlock(&app_lock);
            say("emergency: ambulance, priority green on its way\n");
        }
        else if (strcmp(line, "spawn ns") == 0) {
            os_mutex_lock(&app_lock); app_spawn(3, 0, 0); os_mutex_unlock(&app_lock);
            say("spawned +3 N-S vehicles\n");
        }
        else if (strcmp(line, "spawn ew") == 0) {
            os_mutex_lock(&app_lock); app_spawn(0, 3, 0); os_mutex_unlock(&app_lock);
            say("spawned +3 E-W vehicles\n");
        }
        else if (strcmp(line, "spawn ped") == 0) {
            os_mutex_lock(&app_lock); app_spawn(0, 0, 2); os_mutex_unlock(&app_lock);
            say("spawned +2 pedestrians\n");
        }
        else if (strncmp(line, "hang ", 5) == 0) { inject(&fault_hang, line + 5, "hang"); }
        else if (strncmp(line, "spin ", 5) == 0) { inject(&fault_spin, line + 5, "spin"); }
        else if (strcmp(line, "quiet")  == 0) { tel_quiet = 1; say("quiet: no $TRAF/$SYS - type loud to resume\n"); }
        else if (strcmp(line, "loud")   == 0) { tel_quiet = 0; say("loud: $TRAF and $SYS on\n"); }
        else if (strcmp(line, "reset")  == 0) {
            say("reset\n");
            os_delay(20);
            sys_reset();
        } else {
            say("commands: stats health scan cmp | mode <fixed|adaptive> | scen <bal|asym|ped|rush> |\n"
                "          spawn <ns|ew|ped> | hang <task> | spin <task> | quiet | loud | reset\n");
        }
    }
}
