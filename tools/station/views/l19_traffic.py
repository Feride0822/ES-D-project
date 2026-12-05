"""
l19_traffic.py - Station view for 19_Project_Traffic (Adaptive Traffic Intersection).

Frames:
    $TRAF,<ms>,<mode>,<scen>,<phase>,<rem_ds>,<q_ns>,<q_ew>,<q_ped>,<ped_req>,
          <avg_wait_ms>,<max_wait_ms>,<served>,<fix_ms>,<adp_ms>        10 Hz
    $SYS,<ms>,<idle_permille>,<switches>,<i2c_err>,<oled_bytes>,<feeds>   1 Hz
"""

import time

from .base import BG, COLOURS, DIM, FG, FONT, FONT_BIG, GRID, Strip, View, num

BAD = "#f07178"
GOOD = "#9ad36a"
WARN = "#ffb454"
ACCENT = "#5ec4ff"
ROAD_FILL = "#192029"
FONT_HUGE = ("Consolas", 22, "bold")

PHASES = (
    "N-S GREEN",
    "N-S YELLOW",
    "ALL-RED (NS)",
    "E-W GREEN",
    "E-W YELLOW",
    "ALL-RED (EW)",
    "PED WALK",
    "PED CLEAR",
)
SCENARIOS = ("BALANCED", "ASYM N-S", "PED HEAVY", "RUSH PEAK")


def ints(f, n):
    if len(f) < n:
        return None
    v = [num(x) for x in f[:n]]
    return None if any(not isinstance(x, int) for x in v) else v


class Traffic(View):
    name = "traffic"
    title = "19 - Adaptive Traffic Intersection"
    frames = ("TRAF", "SYS")
    layout = "view"
    help = ("a = toggle Fixed/Adaptive, s = ped button, up = +NS cars, "
            "right = +EW cars, down = scenario, b = reset, 1-5 = demand")

    def __init__(self, canvas, station):
        super().__init__(canvas, station)
        self.traf = None
        self.traf_t = None
        self.wait_strip = Strip(["avg wait s", "max wait s"], span=60, lo=0)
        self.queue_strip = Strip(["N-S", "E-W", "Ped"], span=60, lo=0)

        self.sys = None
        self.sys_t = None
        self.rate = {}
        self.idle = Strip(["idle %"], span=60, lo=0, hi=100)
        self.switch = Strip(["switches/s"], span=60, lo=0)
        self.oled = Strip(["kB/s"], span=60, lo=0)
        self.feeds = Strip(["feeds/s"], span=60, lo=0, hi=8)
        self.bad = 0

    def frame(self, name, f, t):
        if name == "TRAF":
            self._traf(f, t)
        elif name == "SYS":
            self._sys(f, t)

    def _traf(self, f, t):
        v = ints(f, 14)
        if v is None:
            self.bad += 1
            return
        self.traf, self.traf_t = v, t
        self.wait_strip.add(t, **{"avg wait s": v[9] / 1000.0, "max wait s": v[10] / 1000.0})
        self.queue_strip.add(t, **{"N-S": v[5], "E-W": v[6], "Ped": v[7]})

    def _sys(self, f, t):
        v = ints(f, 6)
        if v is None:
            self.bad += 1
            return
        p = self.sys
        if p is not None and v[0] > p[0] and all(a >= b for a, b in zip(v[2:], p[2:])):
            k = 1000.0 / (v[0] - p[0])
            self.rate = {
                "switches": (v[2] - p[2]) * k,
                "bytes": (v[4] - p[4]) * k,
                "feeds": (v[5] - p[5]) * k,
            }
            self.switch.add(t, **{"switches/s": self.rate["switches"]})
            self.oled.add(t, **{"kB/s": self.rate["bytes"] / 1000})
            self.feeds.add(t, **{"feeds/s": self.rate["feeds"]})
        else:
            self.rate = {}
        self.idle.add(t, **{"idle %": v[1] / 10})
        self.sys, self.sys_t = v, t

    def draw(self):
        c, w, h = self.c, self.w, self.h
        c.delete("all")
        c.configure(bg=BG)
        if w >= 760:
            lw = int(w * 0.60)
            self._draw_traf(10, 10, lw - 20, h - 20)
            self._draw_sys(lw, 10, w - lw - 10, h - 20)
        else:
            top = int(h * 0.55)
            self._draw_traf(10, 10, w - 20, top - 20)
            self._draw_sys(10, top, w - 20, h - top - 10)

    def _age(self, t):
        return f"{time.monotonic() - t:.0f} s ago" if t is not None else "never"

    def _draw_lamp(self, cx, cy, r, active_colour):
        self.c.create_oval(cx - r, cy - r, cx + r, cy + r, fill=active_colour, outline=GRID, width=2)

    def _draw_traf(self, x0, y0, w, h):
        c = self.c
        v = self.traf
        if v is None:
            c.create_text(x0 + w / 2, y0 + h / 2, fill=DIM, font=FONT_BIG,
                          text="waiting for $TRAF ... (quiet? type loud)")
            return

        ms, mode, scen, ph, rem_ds, q_ns, q_ew, q_ped, ped_req, avg_ms, max_ms, served, fix_ms, adp_ms = v
        mode_str = "ADAPTIVE" if mode == 1 else "FIXED"
        mode_col = GOOD if mode == 1 else WARN
        scen_str = SCENARIOS[scen] if 0 <= scen < len(SCENARIOS) else "?"
        ph_str = PHASES[ph] if 0 <= ph < len(PHASES) else "?"

        c.create_text(x0, y0, anchor="nw", fill=mode_col, font=FONT_HUGE, text=mode_str)
        c.create_text(x0 + 160, y0 + 6, anchor="nw", fill=ACCENT, font=FONT_BIG,
                      text=f"{scen_str}  |  {ph_str} ({rem_ds / 10:.1f}s)")
        c.create_text(x0 + w, y0 + 8, anchor="ne", fill=DIM, font=FONT,
                      text=f"t = {ms / 1000:.1f} s")

        # Intersection schematic + metrics row
        top = y0 + 42
        box_h = min(220, max(140, int(h * 0.44)))
        map_w = min(260, int(w * 0.48))
        cx, cy = x0 + map_w / 2, top + box_h / 2
        rw = 34

        c.create_rectangle(x0, top, x0 + map_w, top + box_h, fill="#0b0f14", outline=GRID)
        c.create_rectangle(cx - rw, top + 6, cx + rw, top + box_h - 6, fill=ROAD_FILL, outline="")
        c.create_rectangle(x0 + 6, cy - rw, x0 + map_w - 6, cy + rw, fill=ROAD_FILL, outline="")

        ns_col = GOOD if ph == 0 else (WARN if ph == 1 else BAD)
        ew_col = GOOD if ph == 3 else (WARN if ph == 4 else BAD)
        ped_col = GOOD if ph == 6 else (WARN if ph == 7 else BAD)

        self._draw_lamp(cx, top + 20, 9, ns_col)
        self._draw_lamp(x0 + 20, cy, 9, ew_col)
        self._draw_lamp(x0 + map_w - 22, top + box_h - 22, 9, ped_col)
        c.create_text(x0 + map_w - 22, top + box_h - 38, fill=FG, font=FONT,
                      text="WALK" if ph == 6 else ("REQ" if ped_req else "PED"))

        # Vehicle queue blocks
        for i in range(min(q_ns, 8)):
            y = cy - rw - 10 - i * 8
            if y > top + 28:
                c.create_rectangle(cx - 12, y - 5, cx + 12, y, fill=ACCENT, outline="")
        for i in range(min(q_ew, 8)):
            x = cx + rw + 10 + i * 10
            if x + 6 < x0 + map_w - 8:
                c.create_rectangle(x, cy - 12, x + 6, cy + 12, fill=WARN, outline="")

        # Comparison card on the right of schematic
        mx = x0 + map_w + 14
        mw = w - map_w - 14
        c.create_rectangle(mx, top, mx + mw, top + box_h, fill="#0b0f14", outline=GRID)
        rows = [
            ("Queues (NS/EW/Ped)", f"{q_ns} / {q_ew} / {q_ped}", FG),
            ("Served (veh+ped)", f"{served}", FG),
            ("Live avg wait", f"{avg_ms / 1000:.2f} s", ACCENT),
            ("Max wait", f"{max_ms / 1000:.2f} s", BAD if max_ms > 20000 else FG),
            ("FIXED avg wait", f"{fix_ms / 1000:.2f} s" if fix_ms else "-", WARN),
            ("ADAPT avg wait", f"{adp_ms / 1000:.2f} s" if adp_ms else "-", GOOD),
        ]
        if fix_ms and adp_ms:
            pct = (fix_ms - adp_ms) * 100.0 / fix_ms
            rows.append(("Wait improvement", f"{pct:+.1f} %", GOOD if pct > 0 else BAD))
        ry = top + 14
        for label, val, col in rows:
            c.create_text(mx + 10, ry, anchor="nw", fill=DIM, font=FONT, text=label)
            c.create_text(mx + mw - 10, ry, anchor="ne", fill=col, font=FONT, text=val)
            ry += 24

        # Strip charts below
        sy = top + box_h + 10
        rem_h = y0 + h - sy
        if rem_h > 90:
            half = (rem_h - 6) / 2
            self.wait_strip.draw(c, x0, sy, w, half, "wait time (s)")
            self.queue_strip.draw(c, x0, sy + half + 6, w, half, "queue lengths")

    def _draw_sys(self, x0, y0, w, h):
        c = self.c
        v = self.sys
        c.create_text(x0, y0, anchor="nw", fill=FG, font=FONT_BIG, text="health  ($SYS)")
        if v is None:
            c.create_text(x0, y0 + 30, anchor="nw", fill=DIM, font=FONT,
                          text="waiting for $SYS - one a second")
            return
        stale = time.monotonic() - self.sys_t > 2.5
        r = self.rate

        def rate(k, fmt):
            return fmt.format(r[k]) if k in r else "-"

        rows = [
            ("idle", f"{v[1] / 10:5.1f} %", FG),
            ("switches", rate("switches", "{:7.0f} /s"), FG),
            ("OLED", rate("bytes", "{:7.0f} B/s"), FG),
            ("watchdog", f"{rate('feeds', '{:4.1f} /s')}  ({v[5]} feeds)",
             BAD if r.get("feeds", 1) == 0 else GOOD),
            ("I2C errors", f"{v[3]}", BAD if v[3] else GOOD),
            ("last $SYS", self._age(self.sys_t), BAD if stale else DIM),
        ]
        if self.bad:
            rows.append(("bad frames", f"{self.bad}", BAD))
        y = y0 + 30
        for label, text, col in rows:
            c.create_text(x0, y, anchor="nw", fill=DIM, font=FONT, text=label)
            c.create_text(x0 + 110, y, anchor="nw", fill=col, font=FONT, text=text)
            y += 18
        y += 6
        ch = (y0 + h - y) / 4
        if ch < 30:
            return
        for i, (strip, title) in enumerate(((self.idle, "idle - CPU left over"),
                                            (self.switch, "context switches"),
                                            (self.oled, "OLED bytes on I2C"),
                                            (self.feeds, "watchdog feeds"))):
            strip.draw(c, x0, y + i * ch, w, ch - 6, title)
