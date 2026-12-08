# Member 3 — RTOS Platform, Hardware LEDs & Fault Handling

Owned files: `Main.c`, `sys.h`, `shell.c`, `leds.h`, `leds.c`, `diagram.json`.

## Status

| Task | Status |
|---|---|
| 1. 8 LEDs match every phase in Wokwi | **done**: every phase matched, in FIXED and ADAPTIVE; never two greens |
| 2. 60 s `stats` capture, stack ≤ 75 % | **done**: 0 overruns, max stack 73 %, see below |
| 3. Fault injection (`hang leds`, `hang display`, `spin input`) | **done**: hang leds/display pass; spin input only recoverable by the IWDG (absent in Wokwi) |
| 4. Register/bit names checked against `stm32c031xx.h` | **done**, see below |

## Report Section 8: facts checked

Every symbol below was looked up in
`tools/cmsis/Device/ST/STM32C0xx/Include/stm32c031xx.h` (the header the build
uses with `-DSTM32C031xx`). "Pos" is the bit position the header gives.

### Peripheral instances (base addresses)

| Symbol | Header definition | Used in |
|---|---|---|
| `GPIOA` / `GPIOB` | `IOPORT_BASE` 0x5000 0000, GPIOB at +0x400 | `Main.c`, `leds.c` |
| `RCC` | `AHBPERIPH_BASE + 0x1000` | `leds.c`, `prof.c`, `wdog.c` |
| `IWDG` | `APBPERIPH_BASE + 0x3000` | `wdog.c` |
| `TIM14` | `APBPERIPH_BASE + 0x2000` | `prof.c` |
| `DBG` | `APBPERIPH_BASE + 0x15800` | `wdog.c` |

### Registers (struct members, offset)

| Register | Offset | Purpose here |
|---|---|---|
| `RCC->IOPENR` | 0x34 | GPIOB clock gate (`leds_init`) |
| `RCC->APBENR1` | 0x3C | DBG clock gate (`wdog_start`) |
| `RCC->APBENR2` | 0x40 | TIM14 clock gate (`prof_init`) |
| `RCC->CSR2` | 0x60 | reset-cause flags, cleared with RMVF |
| `GPIOx->ODR` | 0x14 | LD4 (PA5) toggle on each watchdog feed |
| `GPIOx->BSRR` | 0x18 | single-store atomic set/reset of the 8 traffic LEDs |
| `DBG->APBFZ1` | 0x08 | freeze IWDG while halted in the debugger |
| `IWDG->KR / PR / RLR / SR` | 0x00 / 0x04 / 0x08 / 0x0C | start, unlock, prescale, reload, update-busy flags |
| `TIM14->CR1 / EGR / CNT / PSC / ARR` | 0x00 / 0x14 / 0x24 / 0x28 / 0x2C | 1 MHz free-running stopwatch |

### Bit fields

| Symbol | Pos | Meaning |
|---|---|---|
| `RCC_IOPENR_GPIOBEN` | 1 | GPIOB clock enable |
| `RCC_APBENR1_DBGEN` | 27 | debug block clock enable |
| `RCC_APBENR2_TIM14EN` | 15 | TIM14 clock enable |
| `DBG_APB_FZ1_DBG_IWDG_STOP` | 12 | IWDG stopped while core halted |
| `IWDG_PR_PR_0`, `IWDG_PR_PR_1` | 0, 1 | PR = 3 → /32 → 1 kHz from 32 kHz LSI |
| `IWDG_RLR_RL` | 0 (12-bit, mask 0xFFF) | RLR = 999 → 1.000 s nominal timeout |
| `IWDG_SR_PVU / RVU / WVU` | 0 / 1 / 2 | prescaler/reload/window update in progress |
| `TIM_CR1_CEN` | 0 | counter enable |
| `TIM_EGR_UG` | 0 | update event: load PSC immediately |
| `RCC_CSR2_RMVF` | 23 | clear reset flags |
| `RCC_CSR2_OBLRSTF` | 25 | option-byte load reset |
| `RCC_CSR2_PINRSTF` | 26 | NRST pin reset |
| `RCC_CSR2_PWRRSTF` | 27 | power-on / brown-out reset |
| `RCC_CSR2_SFTRSTF` | 28 | software reset (`NVIC_SystemReset`) |
| `RCC_CSR2_IWDGRSTF` | 29 | independent watchdog reset |
| `RCC_CSR2_WWDGRSTF` | 30 | window watchdog reset |
| `RCC_CSR2_LPWRRSTF` | 31 | low-power reset |

### Pin map cross-check (`leds.c` ↔ `leds.h` ↔ `diagram.json`)

| Mask bit | Signal | `leds.c` pin | `diagram.json` anode |
|---|---|---|---|
| 0 | NS red | PB0 | `nucleo:PB0.1` |
| 1 | NS yellow | PB1 | `nucleo:PB1` |
| 2 | NS green | PB2 | `nucleo:PB2` |
| 3 | EW red | PB6 | `nucleo:PB6` |
| 4 | EW yellow | PB7 | `nucleo:PB7` |
| 5 | EW green | PB10 | `nucleo:PB10` |
| 6 | Ped don't-walk | PB11 | `nucleo:PB11` |
| 7 | Ped walk | PB12 | `nucleo:PB12.1` |

No conflicts with other pins: PB3/PB4/PB5 are the stick button and buttons A/B,
PB8/PB9 are I2C1 (OLED), PA5 is LD4, PA6 is the buzzer (TIM3), PA0/PA1/PA4 are
ADC inputs. `leds_write()` sets the upper 16 BSRR bits only for the 8 LED pins,
so one store never touches the button or I2C pins.

### Kernel limits

`OS_MAX_TASKS` = 8 (`_lib/os.h`). The firmware creates 7 tasks plus the
kernel's idle task: 8 of 8 slots used, so no further task can be added without
raising the limit.

## Two scheduling fixes in `Main.c` (found in Wokwi)

Build: `arm-none-eabi-gcc` 13.2.1 (Ubuntu), zero warnings. FLASH 24 392 B
(74.4 %), RAM 11 160 B (90.8 %): 1 128 B free, meeting the ≥ 1 KB rule.

1. **Display starved health and shell.** Wokwi's I2C runs at ~100 kHz, so a
   full OLED repaint (1 088 bytes) took ~170 ms against a 50 ms period.
   `os_delay_until()` never sleeps when behind, so the display task (prio 2)
   used all spare CPU: `$SYS` showed idle 0 ‰ and **0 watchdog feeds**, and
   the shell (prio 1) never read typed commands. Fix: an overrun guard. When
   the display task finishes late it restarts its period from now, so it
   always sleeps a full 50 ms. On silicon (400 kHz, ~25 ms a repaint) it
   never fires.
2. **Drawing under `app_lock` blocked the app task.** `task_display` held
   `app_lock` through `oled_clear()` + `app_draw()` (~30 ms in Wokwi). The app
   (20 ms period) and leds tasks waited behind it: **707 app overruns**, resp
   max 36 ms, in a 208 s window. Fix: copy the 184-byte `app_state_t` under the
   lock, then draw from the copy with `ui_draw()` outside it.

## Measurements: `stats` in Wokwi (after both fixes)

Window 131 478 ms (second consecutive `stats`, so counters cover only this
window; stack is the high-water mark since boot):

| task | pri | cpu % | stack used/size (words) | stack % | period | runs | resp avg/max µs | late | over |
|---|---|---|---|---|---|---|---|---|---|
| input | 5 | 0.0 | 34 / 160 | 21 % | 10 ms | 13 144 | 239 / 270 | 0 ms | 0 |
| app | 4 | 0.0 | 56 / 240 | 23 % | 20 ms | 6 572 | 390 / 415 | 0 ms | 0 |
| leds | 3 | 0.7 | 32 / 96 | 33 % | 50 ms | 2 629 | 964 / 3 106 | 2 ms | 0 |
| telem | 3 | 2.2 | 182 / 272 | 67 % | 100 ms | 1 314 | 2 954 / 4 504 | 1 ms | 0 |
| display | 2 | 73.8 | 162 / 224 | 72 % | 50 ms | 631 | 29 069 / 35 315 | 3 ms | 0 |
| health | 1 | 0.0 | 48 / 240 | 20 % | 250 ms | – | – | – | – |
| shell | 1 | 0.1 | 170 / 320 | 53 % | on input | – | – | – | – |
| idle | 0 | 22.9 | 16 / 64 | 25 % | – | – | – | – | – |

`switches 198053, i2c errors 0, oled 1277616 bytes in 1238 flushes, uart tx waits 2313, rx dropped 0`

Highest stack high-water mark seen over all runs: display 164 / 224 = 73 %.

`health`: `watchdog fed 1125 times, 0 checks starved, missing now 0x00`;
reset cause "none recorded" (Wokwi does not model RCC CSR2 reset flags).

For comparison, before fix 2 (208 622 ms window): app 707 overruns, resp max
36 238 µs; leds resp max 36 535 µs, late 36 ms.

Notes for the report:
- In Wokwi the display refreshes ~4.8 Hz (631 runs / 131 s), not 20 Hz: the
  overrun guard trades frame rate for the other tasks' deadlines. Most of its
  73.8 % CPU is I2C busy-wait. Member 4's partial-repaint work would raise the
  frame rate.
- Typing single keys (`a`, `1`–`5`) in the serial terminal does nothing: the
  shell reads whole lines, and only the station's `$KEY` frames reach `kbd`.
  Use the Wokwi buttons (click the diagram, then press `a`) or the station.

## Fix 3: software reset in Wokwi (`sys_reset()` in `Main.c`)

The first `hang leds` run froze VS Code. Logged over `rfc2217://localhost:4000`
and inspected through Wokwi's GDB port (3333): after `NVIC_SystemReset()` the
banner stopped after two lines and the core sat at a garbage PC
(0x0063c031). The boot stack showed `Reset_Handler → main → pad_init`
interrupted, with `EXC_RETURN = 0xFFFFFFFD` (return to the **process** stack)
although no task had started yet: **Wokwi's reset does not clear CONTROL.SPSEL**,
so the first interrupt after the reboot unstacks from a stale task stack. A
second gap: **Wokwi's reset leaves the ADC enabled** (and ignores RCC's
ADCRST), so `adc_init()` failed after the reboot (`pad: buttons only - ADC
failed`).

Every software reset (the health task's forced reset and the shell's `reset`)
now calls `sys_reset()`: disable the ADC with ADDIS, stop SysTick, clear
pending SysTick/PendSV, `CONTROL = 0` (back to MSP), then
`NVIC_SystemReset()`. All of this is redundant on silicon, where the system
reset clears it. Verified: `reset` reboots to the full banner with
`pad: buttons + ADC ready`.

## Fault injection in Wokwi (task 3)

Logged with host timestamps; board time from the `$TRAF` frames (100 ms apart).

| Fault | `health` reports missing | Forced ALL-RED + reset | After reboot | Result |
|---|---|---|---|---|
| `hang leds` | ~200 ms (`missing: leds`) | ~1.65 s after the command (~1.5 s after the last feed) | full banner, traffic from t = 0 | **pass**; LEDs seen freezing, then the three reds, then restart |
| `hang display` | ~250 ms (`missing: display`) | ~1.75 s after the command (~1.5 s after the last feed) | full banner, `pad: buttons + ADC ready` | **pass**; OLED froze, then restart |
| `spin input` | never | never | – | **does not recover in Wokwi** (see below) |

The forced reset fires on the first 250 ms health check at least 1500 ms after
the last watchdog feed, so it lands between 1.5 s and 1.75 s after the fault.

Log excerpt (`hang display`):

```
3.061 hang: display - watch `health`, LD4 and the screen
3.362 health: NOT feeding the watchdog - missing: display (IWDG resets within 1000 ms on silicon)
4.918 health: no IWDG reset after 1500 ms - forcing safe ALL-RED + NVIC_SystemReset()
4.968 === SOC3050 Final Project: Adaptive Traffic Intersection (traffic) ===
5.018   pad      : buttons + ADC ready
```

**`spin input`:** all output stops at `spin: input - watch ...`. GDB shows
the core in the busy loop at `Main.c:138` (`fault_point`). The input task
has the highest priority (5) and never blocks, so no other task runs, the
health task (priority 1) included: there is no report, no forced ALL-RED and
no reset. On silicon the IWDG would stop being fed and reset the chip after
1000 ms. That is exactly the case a hardware watchdog exists for, and a
software monitor living in a task cannot cover it. Wokwi does not implement
the IWDG, so the board stays frozen there.

