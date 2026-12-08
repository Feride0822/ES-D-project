/*
 * sys.h - Shared platform interfaces between Main.c and shell.c.
 */
#ifndef SYS_H
#define SYS_H

#include <stddef.h>
#include <stdint.h>
#include "os.h"
#include "kbd.h"
#include "health.h"
#include "prof.h"

/* Watched periodic tasks.  Index = health counter = prof[] slot = fault bit. */
enum { T_INPUT = 0, T_APP, T_LEDS, T_DISPLAY, T_TEL, T_WATCHED };

extern os_mutex_t print_lock;
extern os_mutex_t bus_lock;
extern os_mutex_t app_lock;
extern os_mutex_t kbd_lock;
extern os_mutex_t mirror_lock;

extern health_t   health;
extern prof_t     prof[T_WATCHED];

extern volatile uint32_t fault_hang;
extern volatile uint32_t fault_spin;
extern volatile uint32_t i2c_errors;
extern uint8_t           oled_ok;
extern uint32_t          boot_flags;
extern kbd_t             kbd;
extern volatile uint8_t  tel_quiet;

void say(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void send_body(const char *body, int len);
void send_raw(const char *buf, size_t len);

#define KEYS_HELP "  keys     : up = +NS cars, right = +EW cars, down = scenario, s = ped walk,\n" \
                  "             a = Fixed/Adaptive mode, b/p = reset stats, 1-5 = demand knob, ? = help\n" \
                  "             (keys: station or Wokwi diagram; this terminal takes shell commands + Enter)\n"
void print_keys(void);

void task_shell(void *arg);
void sys_reset(void) __attribute__((noreturn));  /* Wokwi-safe NVIC_SystemReset(): see Main.c */

#endif
