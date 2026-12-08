"""
l19_traffic.py - Station view for 19_Project_Traffic (Adaptive Traffic Intersection).

Frames:
    $TRAF,<ms>,<mode>,<scen>,<phase>,<rem_ds>,<q_ns>,<q_ew>,<q_ped>,<ped_req>,
          <avg_wait_ms>,<max_wait_ms>,<served>,<fix_ms>,<adp_ms>        10 Hz
    $SYS,<ms>,<idle_permille>,<switches>,<i2c_err>,<oled_bytes>,<feeds>   1 Hz
"""

import time

from .base import BG, DIM, FG, FONT, FONT_BIG, GRID, Strip, View, num

BAD = "#f07178"
GOOD = "#9ad36a"
WARN = "#ffb454"
ACCENT = "#5ec4ff"
ROAD_FILL = "#192029"

# Phase: (headline, one-line explanation, colour key)
PHASES = (
    ("N-S GO", "north-south cars are moving", "ns"),
    ("N-S SLOW", "north-south yellow, about to stop", "ns"),
    ("ALL RED", "all stopped while the junction clears", "red"),
    ("E-W GO", "east-west cars are moving", "ew"),
    ("E-W SLOW", "east-west yellow, about to stop", "ew"),
    ("ALL RED", "all stopped while the junction clears", "red"),
    ("WALK", "pedestrians crossing, all cars stopped", "ped"),
    ("PED CLEAR", "last pedestrians finish crossing", "ped"),
)
SCENARIOS = (
    ("BALANCED", "equal traffic both ways"),
    ("BUSY N-S", "heavy north-south, light east-west"),
    ("PED HEAVY", "many pedestrians"),
    ("RUSH HOUR", "the surge moves around"),
)
NS_COL = ACCENT          # N-S cars, everywhere in this view
EW_COL = "#c792ea"       # E-W cars
LAMP_OFF = "#262c34"
LAMP = {"R": BAD, "Y": WARN, "G": GOOD}


def ints(f, n):
    if len(f) < n:
        return None
    v = [num(x) for x in f[:n]]
    return None if any(not isinstance(x, int) for x in v) else v


def lamps(phase, axis):
    """Which lamp of a signal head is lit: 'R', 'Y' or 'G'."""
    if axis == "ns":
        return "G" if phase == 0 else "Y" if phase == 1 else "R"
    if axis == "ew":
        return "G" if phase == 3 else "Y" if phase == 4 else "R"
    return "G" if phase == 6 else "Y" if phase == 7 else "R"


class Traffic(View):
    name = "traffic"
    title = "19 - Adaptive Traffic Intersection"
    frames = ("TRAF", "SYS")
    layout = "view"
    help = ("a = FIXED/ADAPTIVE   s = pedestrian button   up = +2 N-S cars   "
            "right = +2 E-W cars   down = next scenario   b = restart   1-5 = demand")

    def __init__(self, canvas, station):
        super().__init__(canvas, station)
        self.traf = None
        self.traf_t = None
        self.wait_strip = Strip(["avg wait s", "max wait s"], span=60, lo=0,
                                colours=[FG, BAD])
        self.queue_strip = Strip(["N-S", "E-W", "Ped"], span=60, lo=0,
                                 colours=[NS_COL, EW_COL, GOOD])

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
        if w >= 900:
            lw = int(w * 0.70)
            self._draw_traf(10, 10, lw - 20, h - 20)
            self._draw_sys(lw, 10, w - lw - 10, h - 20)
        else:
            top = int(h * 0.74)
            self._draw_traf(10, 10, w - 20, top - 20)
            self._draw_sys(10, top, w - 20, h - top - 10)

    def _age(self, t):
        return f"{time.monotonic() - t:.0f} s ago" if t is not None else "never"

    # ---- the traffic half --------------------------------------------------

    def _draw_traf(self, x0, y0, w, h):
        c = self.c
        v = self.traf
        if v is None:
            c.create_text(x0 + w / 2, y0 + h / 2, fill=DIM, font=self.fnt(16, True),
                          text="waiting for $TRAF ... (quiet? type loud)")
            return
        ms, mode, scen, ph, rem_ds, q_ns, q_ew, q_ped, ped_req, avg_ms, max_ms, served, fix_ms, adp_ms = v

        head_h = self._draw_header(x0, y0, w, v)
        top = y0 + head_h + 8
        avail = y0 + h - top
        box_h = int(min(avail * 0.62, w * 0.5))
        map_w = min(box_h, int(w * 0.5))
        self._draw_map(x0, top, map_w, box_h, v)
        self._draw_compare(x0 + map_w + 14, top, w - map_w - 14, box_h, v)

        sy = top + box_h + 10
        rem_h = y0 + h - sy
        if rem_h > 90:
            half = (rem_h - 6) / 2
            f = self.fnt(9)
            self.wait_strip.draw(c, x0, sy, w, half, "average and longest wait (s), last 60 s", font=f)
            self.queue_strip.draw(c, x0, sy + half + 6, w, half, "queue lengths, last 60 s", font=f)

    def _draw_header(self, x0, y0, w, v):
        """Mode chip, scenario, and the phase with a draining countdown bar."""
        c = self.c
        ms, mode, scen, ph, rem_ds = v[0], v[1], v[2], v[3], v[4]
        big, mid, small = self.fnt(22, True), self.fnt(13, True), self.fnt(10)
        row = int(big[1] * 2.0)

        mode_str, mode_col = ("ADAPTIVE", GOOD) if mode == 1 else ("FIXED", WARN)
        chip_w = int(big[1] * 7.2)
        c.create_rectangle(x0, y0, x0 + chip_w, y0 + row, fill=mode_col, outline="")
        c.create_text(x0 + chip_w / 2, y0 + row / 2, fill=BG, font=big, text=mode_str)
        c.create_text(x0 + chip_w / 2, y0 + row + 4, anchor="n", fill=DIM, font=small,
                      text="signal timing (press a)")

        sx = x0 + chip_w + 16
        sc_name, sc_desc = SCENARIOS[scen] if 0 <= scen < len(SCENARIOS) else ("?", "")
        c.create_text(sx, y0 + 2, anchor="nw", fill=FG, font=mid, text=f"traffic: {sc_name}")
        c.create_text(sx, y0 + mid[1] * 2 + 4, anchor="nw", fill=DIM, font=small,
                      text="(press down to change)")
        c.create_text(sx, y0 + row + 4, anchor="nw", fill=DIM, font=small,
                      text=sc_desc)

        ph_name, ph_desc, key = PHASES[ph] if 0 <= ph < len(PHASES) else ("?", "", "red")
        ph_col = {"ns": NS_COL, "ew": EW_COL, "ped": GOOD, "red": BAD}[key]
        px = x0 + w * 0.56
        pw = w - (px - x0)
        c.create_text(px, y0 + 2, anchor="nw", fill=ph_col, font=mid, text=ph_name)
        c.create_text(x0 + w, y0 + 2, anchor="ne", fill=FG, font=mid,
                      text=f"{(rem_ds + 9) // 10} s left")
        by, bh = y0 + mid[1] * 2 + 4, max(6, int(mid[1] * 0.6))
        c.create_rectangle(px, by, px + pw, by + bh, outline=GRID)
        # The bar drains from the length of the phase so far + what is left.
        total = rem_ds + max(1, self._phase_elapsed_ds(v))
        frac = max(0.0, min(1.0, rem_ds / total))
        c.create_rectangle(px, by, px + pw * frac, by + bh, fill=ph_col, outline="")
        c.create_text(px, y0 + row + 4, anchor="nw", fill=DIM, font=small, text=ph_desc)
        c.create_text(x0 + w, y0 + row + 4, anchor="ne", fill=DIM, font=small,
                      text=f"t = {ms / 1000:.0f} s")
        return row + small[1] * 2 + 6

    def _phase_elapsed_ds(self, v):
        """Phase time so far, from when this phase was first seen."""
        key = (v[1], v[2], v[3])
        if getattr(self, "_ph_key", None) != key or v[0] < getattr(self, "_ph_ms", 0):
            self._ph_key, self._ph_ms = key, v[0]
        return (v[0] - self._ph_ms) // 100

    def _signal(self, x, y, s, lit, label, font):
        """A three-lamp head, red on top; (x, y) its top-left; s one lamp's size."""
        c = self.c
        c.create_rectangle(x, y, x + s + 8, y + 3 * s + 16, fill="#0b0f14", outline=FG, width=2)
        for i, k in enumerate("RYG"):
            ly = y + 4 + i * (s + 4)
            c.create_oval(x + 4, ly, x + 4 + s, ly + s,
                          fill=LAMP[k] if k == lit else LAMP_OFF, outline="")
        c.create_text(x + (s + 8) / 2, y + 3 * s + 20, anchor="n", fill=DIM,
                      font=font, text=label)

    def _person(self, x, y, r, col):
        """A stick figure whose head is at (x, y), r its head radius."""
        c = self.c
        c.create_oval(x - r, y - r, x + r, y + r, fill=col, outline="")
        c.create_line(x, y + r, x, y + r * 3.2, fill=col, width=2)
        c.create_line(x - r, y + r * 1.8, x + r, y + r * 1.8, fill=col, width=2)
        c.create_line(x, y + r * 3.2, x - r, y + r * 4.6, fill=col, width=2)
        c.create_line(x, y + r * 3.2, x + r, y + r * 4.6, fill=col, width=2)

    def _draw_map(self, x0, top, side_w, side_h, v):
        c = self.c
        ph, q_ns, q_ew, q_ped, ped_req = v[3], v[5], v[6], v[7], v[8]
        x1, y1 = x0 + side_w, top + side_h
        c.create_rectangle(x0, top, x1, y1, fill="#0b0f14", outline=GRID)
        cx, cy = x0 + side_w * 0.5, top + side_h * 0.5
        rw = side_w * 0.10
        c.create_rectangle(cx - rw, top + 1, cx + rw, y1 - 1, fill=ROAD_FILL, outline="")
        c.create_rectangle(x0 + 1, cy - rw, x1 - 1, cy + rw, fill=ROAD_FILL, outline="")

        ns_lit, ew_lit, ped_lit = lamps(ph, "ns"), lamps(ph, "ew"), lamps(ph, "ped")
        lw = max(2, int(side_w / 120))
        if ns_lit != "G":     # stop lines, while that approach must stop
            c.create_line(cx - rw, cy - rw - 4, cx + rw, cy - rw - 4, fill=FG, width=lw)
        if ew_lit != "G":
            c.create_line(cx - rw - 4, cy - rw, cx - rw - 4, cy + rw, fill=FG, width=lw)

        # Crosswalk across the south arm.
        zc = GOOD if ph == 6 else WARN if ph == 7 else "#3a414b"
        zy = cy + rw + 6
        for i in range(6):
            sx = cx - rw + 3 + i * (2 * rw - 6) / 6
            c.create_rectangle(sx, zy, sx + (2 * rw - 6) / 12, zy + rw * 0.9, fill=zc, outline="")

        # Pedestrians: waiting on the kerb right of the crossing; during WALK
        # they walk across it, right to left, as the phase runs.
        pr = max(3, rw * 0.13)
        kerb_x = cx + rw + 10
        if ph in (6, 7):
            span = 2 * rw + 20
            done = self._phase_elapsed_ds(v) / max(1, self._phase_elapsed_ds(v) + v[4])
            for i in range(min(q_ped, 8)):
                x = kerb_x - span * done - (i % 4) * pr * 3
                self._person(x, zy + rw * 0.45 + (i // 4 - 0.5) * pr * 4, pr, GOOD)
        else:
            for i in range(min(q_ped, 12)):
                self._person(kerb_x + (i % 4) * pr * 3, zy + pr * 2 + (i // 4) * pr * 5,
                             pr, WARN if ped_req else FG)

        # Queues: N-S up the north arm, E-W out along the west arm.
        car = rw * 0.55
        gap = car * 0.55
        for i in range(q_ns):
            y = cy - rw - 10 - car - i * (car + gap)
            if y < top + 4:
                break
            c.create_rectangle(cx - car * 0.8, y, cx + car * 0.8, y + car, fill=NS_COL, outline="")
        for i in range(q_ew):
            x = cx - rw - 10 - car - i * (car + gap)
            if x < x0 + 4:
                break
            c.create_rectangle(x, cy - car * 0.8, x + car, cy + car * 0.8, fill=EW_COL, outline="")

        # Signals beside their own approach, labels and counts in the corners.
        def mf(pts, bold=False):        # lettering that grows with the map
            size = max(7, int(pts * side_w / 460))
            return ("Consolas", size, "bold") if bold else ("Consolas", size)

        big, small = mf(18, True), mf(10)
        s = max(8, int(side_w * 0.045))
        hh = 3 * s + 16
        self._signal(cx + rw + 10, cy - rw - 10 - hh, s, ns_lit, "N-S", mf(9))
        self._signal(cx - rw - 10 - (s + 8), cy + rw + 10, s, ew_lit, "E-W", mf(9))
        c.create_text(x0 + 10, top + 8, anchor="nw", fill=NS_COL, font=big, text=f"N-S {q_ns}")
        c.create_text(x0 + 10, top + 8 + big[1] * 1.8, anchor="nw", fill=DIM, font=small,
                      text="cars waiting")
        c.create_text(x0 + 10, y1 - 8 - small[1] * 1.8, anchor="sw", fill=EW_COL, font=big,
                      text=f"E-W {q_ew}")
        c.create_text(x0 + 10, y1 - 8, anchor="sw", fill=DIM, font=small, text="cars waiting")

        # Pedestrian sign, bottom-right.
        sign = {"G": ("WALK", GOOD), "Y": ("FINISH", WARN), "R": ("DON'T WALK", BAD)}[ped_lit]
        c.create_text(x1 - 10, y1 - 8 - small[1] * 3.6, anchor="se", fill=sign[1],
                      font=mf(13, True), text=sign[0])
        c.create_text(x1 - 10, y1 - 8 - small[1] * 1.8, anchor="se", fill=FG, font=small,
                      text=f"{q_ped} pedestrian{'s' if q_ped != 1 else ''} waiting")
        c.create_text(x1 - 10, y1 - 8, anchor="se", fill=WARN if ped_req else DIM, font=small,
                      text="button pressed" if ped_req else "no request")

    def _draw_compare(self, mx, top, mw, box_h, v):
        """The project's question: does adaptive timing cut the average wait?"""
        c = self.c
        mode, avg_ms, max_ms, served, fix_ms, adp_ms = v[1], v[9], v[10], v[11], v[12], v[13]
        q_ns, q_ew, q_ped = v[5], v[6], v[7]
        c.create_rectangle(mx, top, mx + mw, top + box_h, fill="#0b0f14", outline=GRID)
        mid, small, big = self.fnt(13, True), self.fnt(10), self.fnt(20, True)
        pad = 14
        y = top + pad
        c.create_text(mx + pad, y, anchor="nw", fill=FG, font=mid, text="Average wait per person")
        y += mid[1] * 2
        c.create_text(mx + pad, y, anchor="nw", fill=DIM, font=small,
                      text="same random traffic for both modes - lower is better")
        y += small[1] * 2.6

        scale = max(fix_ms, adp_ms, 1)
        bar_h = big[1] * 1.9
        for label, val, col, running in (("FIXED", fix_ms, WARN, mode == 0),
                                         ("ADAPTIVE", adp_ms, GOOD, mode == 1)):
            c.create_text(mx + pad, y, anchor="nw", fill=col, font=mid,
                          text=label + ("   < running now" if running else ""))
            y += mid[1] * 1.9
            bw = mw - 2 * pad
            c.create_rectangle(mx + pad, y, mx + pad + bw, y + bar_h, outline=GRID)
            if val or running:
                c.create_rectangle(mx + pad, y, mx + pad + bw * val / scale, y + bar_h,
                                   fill=col, outline="")
                c.create_text(mx + pad + 8, y + bar_h / 2, anchor="w", fill=BG if val else FG,
                              font=big, text=f"{val / 1000:.1f} s")
            else:
                c.create_text(mx + pad + 8, y + bar_h / 2, anchor="w", fill=DIM, font=small,
                              text="not measured yet - press a to run this mode")
            y += bar_h + 10

        if fix_ms and adp_ms:
            pct = (fix_ms - adp_ms) * 100.0 / fix_ms
            word = "shorter" if pct >= 0 else "LONGER"
            c.create_text(mx + pad, y, anchor="nw", fill=GOOD if pct >= 0 else BAD, font=mid,
                          text=f"adaptive waits are {abs(pct):.0f} % {word}")
        y += mid[1] * 2.2

        rows = [
            ("longest wait so far", f"{max_ms / 1000:.1f} s", BAD if max_ms > 20000 else FG),
            ("served (cars + people)", f"{served}", FG),
            ("waiting now  N-S / E-W / ped", f"{q_ns} / {q_ew} / {q_ped}", FG),
            ("this run's average so far", f"{avg_ms / 1000:.1f} s", ACCENT),
        ]
        for label, val, col in rows:
            if y + small[1] * 2 > top + box_h:
                break
            c.create_text(mx + pad, y, anchor="nw", fill=DIM, font=small, text=label)
            c.create_text(mx + mw - pad, y, anchor="ne", fill=col, font=small, text=val)
            y += small[1] * 2.1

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
