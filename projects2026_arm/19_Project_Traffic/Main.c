/*
 * Main.c - Adaptive Traffic Intersection RTOS platform (STM32C031C6).
 *
 *   task      rate     prio  does                                   beats?
 *   input     100 Hz    5    buttons + stick + knob; owns TIM3 beep  yes
 *   app        50 Hz    4    app_step(): traffic sim & signal FSM    yes
 *   leds       20 Hz    3    leds_write(): 8 traffic LEDs on GPIOB   yes
 *   telem      10 Hz    3    $TRAF frames; $SYS once a second        yes
 *   display    20 Hz    2    app_draw(), oled_flush(), $FB mirror    yes
 *   health      4 Hz    1    refresh IWDG if ALL 5 beat; LD4 PA5     -
 *   shell     on input  1    stats, health, mode, scen, spawn, cmp   -
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "stm32c031xx.h"
#include "gpio.h"
#include "os.h"
#include "uart.h"
#include "proto.h"
#include "i2c.h"
#include "oled.h"
#include "adc.h"
#include "pad.h"
#include "beep.h"
#include "kbd.h"
#include "mirror.h"
#include "wdog.h"
#include "health.h"
#include "prof.h"
#include "leds.h"
#include "app.h"
#include "ui.h"
#include "sys.h"

#define BAUD            115200u
#define LED_PIN         5u          /* PA5 = LD4: blinks while watchdog fed */

#define INPUT_MS        10u
#define LEDS_MS         50u
#define TEL_MS          100u
#define DISPLAY_MS      50u
#define HEALTH_MS       250u
#define FORCE_AFTER_MS  1500u

enum { PRIO_SHELL = 1, PRIO_HEALTH = 1, PRIO_DISPLAY = 2,
       PRIO_TEL = 3, PRIO_LEDS = 3, PRIO_APP = 4, PRIO_INPUT = 5 };

#define STACK(name, words) static uint32_t name[words] __attribute__((aligned(8)))
#define W_INPUT   160u
#define W_APP     240u
#define W_LEDS     96u
#define W_TEL     272u
#define W_DISP    224u
#define W_HEALTH  232u
#define W_SHELL   320u
STACK(stk_input, W_INPUT);  STACK(stk_app, W_APP);        STACK(stk_leds, W_LEDS);
STACK(stk_tel, W_TEL);      STACK(stk_disp, W_DISP);      STACK(stk_health, W_HEALTH);
STACK(stk_shell, W_SHELL);

os_mutex_t print_lock, bus_lock, app_lock, kbd_lock, mirror_lock;
health_t   health;
prof_t     prof[T_WATCHED] = {
    [T_INPUT]   = { .name = "input",   .period_ms = INPUT_MS },
    [T_APP]     = { .name = "app",     .period_ms = APP_PERIOD_MS },
    [T_LEDS]    = { .name = "leds",    .period_ms = LEDS_MS },
    [T_DISPLAY] = { .name = "display", .period_ms = DISPLAY_MS },
    [T_TEL]     = { .name = "telem",   .period_ms = TEL_MS },
};
volatile uint32_t fault_hang, fault_spin, i2c_errors;
uint8_t           oled_ok;
uint32_t          boot_flags;
kbd_t             kbd;
volatile uint8_t  tel_quiet;

static pad_t shared_pad;
static volatile uint16_t snd_hz, snd_ms;
static volatile uint8_t  snd_req;

void say(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    os_mutex_lock(&print_lock);
    vprintf(fmt, ap);
    os_mutex_unlock(&print_lock);
    va_end(ap);
}

void send_body(const char *body, int len)
{
    if (len <= 0) { return; }
    say("$%s*%02X\n", body, (unsigned)proto_checksum(body, (size_t)len));
}

int _write(int fd, const char *buf, int len);

void send_raw(const char *buf, size_t len)
{
    os_mutex_lock(&print_lock);
    _write(1, buf, (int)len);
    os_mutex_unlock(&print_lock);
}

void app_sound(uint32_t hz, uint32_t ms)
{
    snd_hz  = (uint16_t)(hz > 20000u ? 20000u : hz);
    snd_ms  = (uint16_t)(ms > 2000u ? 2000u : ms);
    snd_req = 1;
}

/* Every software reset goes through here.  Wokwi's NVIC_SystemReset()
 * restarts the core without clearing CONTROL: thread mode stays on the
 * process stack (SPSEL = 1), so the first interrupt after the reboot - inside
 * pad_init(), long before os_start() - returns with EXC_RETURN 0xFFFFFFFD,
 * unstacks a frame from the wrong stack and runs off to a garbage PC (and
 * VS Code lags).  Seen with GDB on Wokwi's port 3333.  Wokwi's reset also
 * leaves the ADC enabled, so adc_init() fails after the reboot ("pad: buttons
 * only - ADC failed"; Wokwi ignores RCC's ADCRST).  So: disable the ADC
 * with ADDIS, stop the tick, clear
 * pending tick/PendSV, go back to the main stack, then reset.  On silicon
 * the system reset clears all of this anyway: redundant there. */
void sys_reset(void)
{
    if (ADC1->CR & ADC_CR_ADEN) {               /* RM0490: disable with ADDIS */
        ADC1->CR |= ADC_CR_ADDIS;
        for (uint32_t n = 0; n < 100000u && (ADC1->CR & ADC_CR_ADEN); n++) { }
    }
    SysTick->CTRL = 0u;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    __set_CONTROL(0u);          /* SPSEL = 0: MSP from here on */
    __ISB();
    NVIC_SystemReset();
}

static void fault_point(uint32_t t)
{
    if (fault_spin & (1u << t)) { for (;;) { } }
    if (fault_hang & (1u << t)) { for (;;) { os_delay(1000); } }
}

static void task_input(void *arg)
{
    (void)arg;
    uint32_t last = os_ticks();
    for (;;) {
        os_delay_until(&last, INPUT_MS);
        prof_begin(&prof[T_INPUT], last, os_ticks());
        fault_point(T_INPUT);

        pad_t p;
        pad_read(&p);
        os_mutex_lock(&kbd_lock);
        kbd_apply(&kbd, &p, os_ticks());
        os_mutex_unlock(&kbd_lock);

        __disable_irq();
        p.pressed  |= shared_pad.pressed;
        p.released |= shared_pad.released;
        shared_pad  = p;
        __enable_irq();

        uint32_t now = os_ticks();
        if (snd_req) { snd_req = 0; beep(snd_hz, snd_ms, now); }
        beep_poll(now);

        prof_end(&prof[T_INPUT]);
        health_beat(&health, T_INPUT);
    }
}

static void task_app(void *arg)
{
    (void)arg;
    uint32_t last = os_ticks();
    for (;;) {
        os_delay_until(&last, APP_PERIOD_MS);
        prof_begin(&prof[T_APP], last, os_ticks());
        fault_point(T_APP);

        pad_t p;
        __disable_irq();
        p = shared_pad;
        shared_pad.pressed = shared_pad.released = 0;
        __enable_irq();

        os_mutex_lock(&app_lock);
        app_step(APP_PERIOD_MS, &p);
        os_mutex_unlock(&app_lock);

        prof_end(&prof[T_APP]);
        health_beat(&health, T_APP);
    }
}

/* Dedicated GPIO output task: owns the 8 traffic LEDs on GPIOB. */
static void task_leds(void *arg)
{
    (void)arg;
    uint32_t last = os_ticks();
    for (;;) {
        os_delay_until(&last, LEDS_MS);
        prof_begin(&prof[T_LEDS], last, os_ticks());
        fault_point(T_LEDS);

        os_mutex_lock(&app_lock);
        uint8_t mask = app_led_mask();
        os_mutex_unlock(&app_lock);
        leds_write(mask);

        prof_end(&prof[T_LEDS]);
        health_beat(&health, T_LEDS);
    }
}

static void task_display(void *arg)
{
    (void)arg;
    uint32_t last = os_ticks();
    for (;;) {
        os_delay_until(&last, DISPLAY_MS);
        prof_begin(&prof[T_DISPLAY], last, os_ticks());
        fault_point(T_DISPLAY);

        /* Hold app_lock only for a 184-byte copy, then draw from the copy.
         * Drawing under the lock took ~30 ms in Wokwi and blocked app (20 ms
         * period) and leds behind it: 707 app overruns in a 208 s `stats`. */
        static app_state_t snap;
        os_mutex_lock(&app_lock);
        snap = *app_state();
        os_mutex_unlock(&app_lock);
        oled_clear();
        ui_draw(&snap);

        if (oled_ok) {
            os_mutex_lock(&bus_lock);
            int rc = oled_flush_changed();
            os_mutex_unlock(&bus_lock);
            if (rc != 0) { i2c_errors++; }
        }

        static char frame[MIRROR_FRAME_MAX];
        for (int i = 0; i < 2 && uart_tx_room() >= MIRROR_FRAME_MAX; i++) {
            os_mutex_lock(&mirror_lock);
            size_t len = mirror_next(frame, sizeof frame, os_ticks());
            os_mutex_unlock(&mirror_lock);
            if (len == 0) { break; }
            send_raw(frame, len);
        }

        prof_end(&prof[T_DISPLAY]);
        health_beat(&health, T_DISPLAY);

        /* Overrun guard.  Wokwi's I2C runs at ~100 kHz, so a full repaint
         * takes longer than DISPLAY_MS; os_delay_until() never sleeps when
         * behind, and this task would starve health and shell (priority 1):
         * no watchdog feeds, no shell input.  When late, restart the period
         * from now so the next wait is a full DISPLAY_MS of sleep.  On
         * silicon the flush fits the period and this never fires. */
        uint32_t done = os_ticks();
        if (done - last >= DISPLAY_MS) { last = done; }
    }
}

static os_task_t *idle_task(void)
{
    for (uint32_t i = 0; i < os_task_count(); i++) {
        os_task_t *t = os_task(i);
        if (t && strcmp(t->name, "idle") == 0) { return t; }
    }
    return 0;
}

static void task_tel(void *arg)
{
    (void)arg;
    char body[80];
    uint32_t last = os_ticks(), n = 0, idle_prev = 0, t_prev = last;
    for (;;) {
        os_delay_until(&last, TEL_MS);
        prof_begin(&prof[T_TEL], last, os_ticks());
        fault_point(T_TEL);

        os_mutex_lock(&app_lock);
        int len = app_telemetry(body, sizeof body);
        os_mutex_unlock(&app_lock);
        if (len >= (int)sizeof body) { len = (int)sizeof body - 1; }
        if (!tel_quiet) { send_body(body, len); }

        if (++n % 10u == 0u) {
            os_task_t *idle = idle_task();
            uint32_t now = os_ticks(), it = idle ? idle->ticks : 0;
            uint32_t permille = (now != t_prev) ? (it - idle_prev) * 1000u / (now - t_prev) : 0;
            idle_prev = it;  t_prev = now;
            len = snprintf(body, sizeof body, "SYS,%lu,%lu,%lu,%lu,%lu,%lu",
                           (unsigned long)now, (unsigned long)permille,
                           (unsigned long)os_switches(), (unsigned long)i2c_errors,
                           (unsigned long)oled_bytes_sent(), (unsigned long)health.feeds);
            if (!tel_quiet) { send_body(body, len); }
        }

        prof_end(&prof[T_TEL]);
        health_beat(&health, T_TEL);
    }
}

static void task_health(void *arg)
{
    (void)arg;
    uint32_t last = os_ticks(), reported = 0;
    for (;;) {
        os_delay_until(&last, HEALTH_MS);
        int verdict = health_check(&health, os_ticks());

        if (verdict == HEALTH_FEED) {
            wdog_feed();
            GPIOA->ODR ^= 1u << LED_PIN;
            if (reported) { say("health: all tasks beating again\n"); reported = 0; }
            continue;
        }
        if (health.missing != reported) {
            char names[48] = "";
            for (uint32_t i = 0; i < T_WATCHED; i++) {
                if (health.missing & (1u << i)) {
                    strncat(names, " ", sizeof names - strlen(names) - 1u);
                    strncat(names, prof[i].name, sizeof names - strlen(names) - 1u);
                }
            }
            say("health: NOT feeding the watchdog - missing:%s (IWDG resets within %u ms on silicon)\n",
                names, WDOG_TIMEOUT_MS);
            reported = health.missing;
        }
        if (verdict == HEALTH_FORCE) {
            leds_write(LED_SAFE_ALL_RED);
            say("health: no IWDG reset after %u ms - forcing safe ALL-RED + NVIC_SystemReset()\n",
                FORCE_AFTER_MS);
            os_delay(50);
            sys_reset();
        }
    }
}

int main(void)
{
    boot_flags = wdog_reset_flags();
    uart_init(SystemCoreClock, BAUD);
    printf("\n=== SOC3050 Final Project: Adaptive Traffic Intersection (%s) ===\n", APP_NAME);
    printf("  reset    : %s (CSR2 0x%08lX)\n", wdog_reset_cause(boot_flags),
           (unsigned long)boot_flags);

    int a = pad_init();
    printf("  pad      : %s\n", a == 0 ? "buttons + ADC ready" : "buttons only - ADC failed");
    pin_mode(GPIOA, LED_PIN, MODE_OUTPUT);
    leds_init();
    printf("  leds     : GPIOB PB0/1/2 (NS), PB6/7/10 (EW), PB11/12 (PED) -> ALL-RED\n");

    i2c_init();
    int o = oled_init();
    oled_ok = (uint8_t)(o == 0);
    printf("  oled     : %s\n", o == 0 ? "SSD1306 at 0x3C" : o == I2C_NACK ? "no ACK at 0x3C"
                                     : "bus timeout");

    beep_init();
    prof_init();

    uint32_t seed = (uint32_t)adc_read(ADC_CH_VREFINT) * 2654435761u
                  ^ (uint32_t)adc_read(ADC_CH_PA4);
    app_init(seed);

    health_init(&health, T_WATCHED, FORCE_AFTER_MS, 0);
    int w = wdog_start();
    printf("  watchdog : IWDG %u ms%s, fed by health every %u ms if all %u tasks beat\n",
           WDOG_TIMEOUT_MS, w == 0 ? "" : " (update flags stuck)", HEALTH_MS, (unsigned)T_WATCHED);
    printf("  shell    : stats health scan hang spin reset quiet loud | mode scen spawn cmp\n");
    printf("  station  : uv run tools/station/station.py --view traffic\n");
    printf("%s\n", KEYS_HELP);
    kbd_init(&kbd);
    beep(660, 60, 0);

    os_task_create("input",   task_input,   0, stk_input,  W_INPUT,  PRIO_INPUT);
    os_task_create("app",     task_app,     0, stk_app,    W_APP,    PRIO_APP);
    os_task_create("leds",    task_leds,    0, stk_leds,   W_LEDS,   PRIO_LEDS);
    os_task_create("telem",   task_tel,     0, stk_tel,    W_TEL,    PRIO_TEL);
    os_task_create("display", task_display, 0, stk_disp,   W_DISP,   PRIO_DISPLAY);
    os_task_create("health",  task_health,  0, stk_health, W_HEALTH, PRIO_HEALTH);
    os_task_create("shell",   task_shell,   0, stk_shell,  W_SHELL,  PRIO_SHELL);
    os_start();
}
