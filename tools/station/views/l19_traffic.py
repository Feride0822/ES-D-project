"""
l19_traffic.py - Station view for 19_Project_Traffic (Adaptive Traffic Intersection).

Frames:
    $TRAF,<ms>,<mode>,<scen>,<phase>,<rem_ds>,<q_ns>,<q_ew>,<q_ped>,<ped_req>,
          <avg_wait_ms>,<max_wait_ms>,<served>,<fix_ms>,<adp_ms>,
          <walk 0|1|2>,<people who walk with N-S green>,
          <ambulance 0|1 N-S|2 E-W>                                     10 Hz
    $TWIN,<mode>,<phase>,<q_ns>,<q_ew>,<q_ped>,<q_ped_ns>,<walk>,<avg_ms>,
          <ambulance>      fast mode only: the other mode on the same traffic
    $SYS,<ms>,<idle_permille>,<switches>,<i2c_err>,<oled_bytes>,<feeds>   1 Hz
"""

import time

from . import scene3d as s3
from .base import BG, DIM, FG, GRID, Strip, View, num

BAD = "#f07178"
GOOD = "#9ad36a"
WARN = "#ffb454"
ACCENT = "#5ec4ff"

# Phase: (headline, one-line explanation, colour key)
PHASES = (
    ("N-S GO", "north-south cars are moving", "ns"),
    ("N-S SLOW", "north-south yellow, about to stop", "ns"),
    ("ALL RED", "all stopped while the junction clears", "red"),
    ("E-W GO", "east-west cars are moving", "ew"),
    ("E-W SLOW", "east-west yellow, about to stop", "ew"),
    ("ALL RED", "all stopped while the junction clears", "red"),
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

R = 3.5                         # half a road's width, m
ROAD_FILL3 = "#2b313a"
CROSS_S = {"car": 2.5, "ped": 4.0}              # seconds to leave the picture
STOP = R + 4.4                                  # first queued car, from the centre
GAP = 3.4                                       # car to car
FAR = 48.0                                      # where newcomers appear
SPEED = {"car": 16.0, "ped": 5.0}               # m/s while arriving


def arm_xy(arm, u, d):
    """A point on one of the four arms (0 north, 1 west, 2 south, 3 east):
    d out from the centre, u across.  Traffic keeps right, so the lane coming
    in is u = -R/2 on every arm."""
    return ((u, d), (-d, u), (-u, -d), (d, -u))[arm]


def share(total, parts, i):
    """The board counts N-S, E-W and people; the picture deals them out."""
    return (total + parts - 1 - i) // parts
# camera: x, y, z, pitch down (deg), heading (deg, 0 = north, + = east)
SHOTS = {
    "o": (11.0, -22.0, 15.0, 30.0, -27.0),
    "c": (9.0, -7.0, 11.0, 28.0, -48.0),
    "p": (1.0, -19.0, 9.5, 26.0, -3.0),
}


def _clip(pts, dist):
    """Sutherland-Hodgman: keep the part of a polygon where dist(p) >= 0."""
    out = []
    for i, b in enumerate(pts):
        a = pts[i - 1]
        da, db = dist(a), dist(b)
        if (da >= 0) != (db >= 0):
            k = da / (da - db)
            out.append(tuple(a[j] + k * (b[j] - a[j]) for j in range(len(a))))
        if db >= 0:
            out.append(b)
    return out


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
    return "R"


def walk_lamp(phase, walk, arm):
    """The walk signal of one arm's crossing.  It opens beside the parallel
    green: N-S green (phase 0) the west and east arms, E-W green the others."""
    open_now = phase == (0 if arm in (1, 3) else 3)
    return "G" if open_now and walk == 1 else "Y" if open_now and walk == 2 else "R"


class Traffic(View):
    name = "traffic"
    title = "19 - Adaptive Traffic Intersection"
    frames = ("TRAF", "SYS", "FAST", "TWIN")
    layout = "view"
    help = ("VIEW: c = cars  p = pedestrians  o = whole junction  v = side by side   AMBULANCE: n = N-S  w = E-W\n"
            "a = FIXED/ADAPTIVE   s = pedestrian button   up/right = +2 cars   "
            "down = scenario   b = restart   1-5 = demand")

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
        self.feed_rate = None
        self.bad = 0
        self.fast = False        # host/fast.c, not a board

        self.shot = "o"
        self.cam = None          # [x, y, z, pitch, heading], glides to SHOTS[shot]
        self.cam_t = 0.0
        self.movers = []         # (kind, arm, index, start time): leaving
        self.cars = [[], [], [], []]     # per arm: each waiting car's d
        self.peds = [[], [], [], []]     # per arm: each waiting person's walk left
        self.move_t = None
        self.split = False
        self.twin = None                 # the last $TWIN, as a $TRAF-shaped list
        self.twin_anim = ([], [[], [], [], []], [[], [], [], []], None)
        self.amb_t = {}                  # arm -> when its ambulance appeared

    def key(self, ch):
        if ch == "v":
            self.split = not self.split
            return True
        if ch in ("n", "w"):
            self.station.send_line("emergency " + ("ns" if ch == "n" else "ew"))
            return True
        if ch in SHOTS:
            self.shot = ch
            return True
        return False

    def frame(self, name, f, t):
        if name == "TRAF":
            self._traf(f, t)
        elif name == "TWIN":
            self._twin(f, t)
        elif name == "FAST":
            self.fast = True
        elif name == "SYS":
            self._sys(f, t)

    def _swap(self):
        """Trade the animation state with the twin junction's."""
        mine = (self.movers, self.cars, self.peds, self.move_t)
        self.movers, self.cars, self.peds, self.move_t = self.twin_anim
        self.twin_anim = mine

    def _twin(self, f, t):
        v = ints(f, 9)
        if v is None or self.traf is None:
            return
        mode, ph, q_ns, q_ew, q_ped, q_ped_ns, walk, avg_ms, amb = v
        new = list(self.traf)
        new[1], new[3], new[5], new[6], new[7] = mode, ph, q_ns, q_ew, q_ped
        new[9], new[14], new[15], new[16] = avg_ms, walk, q_ped_ns, amb
        self._swap()
        self._departures(self.twin, new, t)
        self._swap()
        self.twin = new

    def _traf(self, f, t):
        v = ints(f, 17)
        if v is None:
            self.bad += 1
            # 14 fields: firmware from before the 17-field $TRAF (walk state,
            # crossing queue, emergency).  Main.hex is not in git, so a pull
            # leaves the board running the old build until it is rebuilt.
            self.old_fw = len(f) == 14
            return
        self.old_fw = False
        self._departures(self.traf, v, t)
        self.traf, self.traf_t = v, t
        self.wait_strip.add(t, **{"avg wait s": v[9] / 1000.0, "max wait s": v[10] / 1000.0})
        self.queue_strip.add(t, **{"N-S": v[5], "E-W": v[6], "Ped": v[7]})

    def _sys(self, f, t):
        v = ints(f, 6)
        if v is None:
            self.bad += 1
            return
        p = self.sys
        ok = p is not None and v[0] > p[0] and v[5] >= p[5]
        self.feed_rate = (v[5] - p[5]) * 1000.0 / (v[0] - p[0]) if ok else None
        self.sys, self.sys_t = v, t

    def _departures(self, old, new, t):
        """The board sends counts, not cars: a count that fell is that many
        leaving, one that rose is that many arriving."""
        restart = old is None or new[0] < old[0] or new[1:3] != old[1:3]
        if restart:
            self.movers = []
            self.cars = [[], [], [], []]
            self.peds = [[], [], [], []]
        self.movers = [m for m in self.movers if t - m[3] < CROSS_S[m[0]] + 2.0]
        for arm, i, half in ((0, 5, 0), (2, 5, 1), (1, 6, 0), (3, 6, 1)):
            self._queue(self.cars[arm], "car", arm, min(share(new[i], 2, half), 10), t)
        for arm, half in ((1, 0), (3, 1), (0, 0), (2, 1)):
            waiting = new[15] if arm in (1, 3) else new[7] - new[15]
            self._queue(self.peds[arm], "ped", arm, min(share(max(0, waiting), 2, half), 6), t)

    def _queue(self, line, kind, arm, want, t):
        gone = len(line) - want
        for n in range(gone):
            line.pop(0)                  # the front leaves; the rest roll forward
            self.movers.append((kind, arm, n, t + n * 0.3))
        while len(line) < want:          # newcomers start well back, in file
            if kind == "car":
                line.append(max([FAR] + [d + GAP for d in line]))
            else:
                line.append(9.0 + len(line))

    def _advance(self, now):
        dt = 0.0 if self.move_t is None else min(0.2, now - self.move_t)
        self.move_t = now
        for line in self.cars:
            for i, d in enumerate(line):
                line[i] = max(STOP + i * GAP, d - SPEED["car"] * dt)
        for line in self.peds:
            for i, left in enumerate(line):
                line[i] = max(0.0, left - SPEED["ped"] * dt)

    def draw(self):
        c, w, h = self.c, self.w, self.h
        c.delete("all")
        c.configure(bg=BG)
        x0, y0, w, h = 10, 10, w - 20, h - 20
        v = self.traf
        if v is None:
            if getattr(self, "old_fw", False):
                c.create_text(x0 + w / 2, y0 + h / 2, fill="#f07178", font=self.fnt(16, True),
                              justify="center",
                              text="the board runs OLD firmware (14-field $TRAF, this view needs 17)\n"
                                   "rebuild: sh build.sh  (Windows: build.bat), then restart Wokwi")
            else:
                c.create_text(x0 + w / 2, y0 + h / 2, fill=DIM, font=self.fnt(16, True),
                              text="waiting for $TRAF ... (quiet? type loud)")
            return
        top = y0 + self._draw_header(x0, y0, w, v) + 8
        foot = 20
        avail = y0 + h - foot - top
        scene_h = int(avail * 0.74)
        scene_w = int(w * 0.70)
        if self.split and self.twin is not None:
            half = (scene_w - 6) // 2
            self._draw_scene(x0, top, half, scene_h, v, small_labels=True)
            self._swap()
            self._draw_scene(x0 + half + 6, top, half, scene_h, self.twin, small_labels=True)
            self._swap()
        else:
            self._draw_scene(x0, top, scene_w, scene_h, v)
        self._draw_compare(x0 + scene_w + 10, top, w - scene_w - 10, scene_h, v)
        sy = top + scene_h + 8
        rest = avail - scene_h - 8
        if rest > 50:
            half = (w - 8) / 2
            f = self.fnt(9)
            self.wait_strip.draw(c, x0, sy, half, rest, "wait (s), last 60 s", font=f)
            self.queue_strip.draw(c, x0 + half + 8, sy, half, rest, "queues, last 60 s", font=f)
        self._draw_health(x0, y0 + h, v)

    def _draw_health(self, x0, y1, v):
        age = None if self.traf_t is None else time.monotonic() - self.traf_t
        text, col = "board live", GOOD
        if self.fast:
            text, col = "FAST MODE - traffic code running on this PC, not on the board", WARN
        if age is not None and age > 2.0:
            text, col = f"NO DATA for {age:.0f} s - " + ("did fast mode stop?" if self.fast
                                                         else "is the Wokwi tab visible?"), BAD
        if self.sys is not None:
            s = self.sys
            rate = "-" if self.feed_rate is None else f"{self.feed_rate:.1f}/s"
            text += f"    idle {s[1] / 10:.0f} %    watchdog {rate}    I2C errors {s[3]}"
        if self.bad:
            text += f"    bad frames {self.bad}"
        self.c.create_text(x0, y1, anchor="sw", fill=col, font=self.fnt(10), text=text)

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

    # ---- the 3D junction ---------------------------------------------------
    # x east, y north, z up, metres.  N-S cars come down the north arm, E-W
    # cars come in from the west; the crossing is over the south arm.

    def _camera(self, x0, y0, w, h):
        now = time.monotonic()
        goal = SHOTS[self.shot]
        if self.cam is None:
            self.cam = list(goal)
        k = min(1.0, (now - self.cam_t) * 5.0)
        self.cam = [a + (b - a) * k for a, b in zip(self.cam, goal)]
        self.cam_t = now
        x, y, z, pitch, heading = self.cam
        cam = s3.Camera(pos=(x, y, z), pitch_deg=pitch, heading_deg=heading)
        cam.fit(w, h, x0, y0)
        return cam

    def _poly(self, cam, pts, fill, outline=""):
        """A 3D polygon, cut at the near plane and at the edges of the scene
        (a Tk canvas cannot clip, and the side panel is next door)."""
        q = [cam.to_cam(p) for p in pts]
        q = _clip(q, lambda p: p[2] - cam.NEAR)
        scr = [(cam.cx + cam.f * x / z, cam.cy - cam.f * y / z) for x, y, z in q]
        x1, y1 = cam.x0 + cam.w, cam.y0 + cam.h
        for dist in (lambda p: p[0] - cam.x0, lambda p: x1 - p[0],
                     lambda p: p[1] - cam.y0, lambda p: y1 - p[1]):
            scr = _clip(scr, dist)
        if len(scr) >= 3:
            self.c.create_polygon([n for p in scr for n in p], fill=fill, outline=outline)

    def _ground(self, cam, ax, ay, bx, by, fill):
        self._poly(cam, [(ax, ay, 0), (bx, ay, 0), (bx, by, 0), (ax, by, 0)], fill)

    def _box(self, cam, x, y, z, sx, sy, sz, col):
        """A solid box standing on height z, centred on (x, y).  Only the faces
        turned towards the camera are drawn."""
        ax, bx, ay, by, tz = x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2, z + sz
        px, py, pz = cam.pos
        if py < ay:
            self._poly(cam, [(ax, ay, z), (bx, ay, z), (bx, ay, tz), (ax, ay, tz)], s3.blend(col, BG, 0.25))
        if py > by:
            self._poly(cam, [(ax, by, z), (bx, by, z), (bx, by, tz), (ax, by, tz)], s3.blend(col, BG, 0.25))
        if px < ax:
            self._poly(cam, [(ax, ay, z), (ax, by, z), (ax, by, tz), (ax, ay, tz)], s3.blend(col, BG, 0.45))
        if px > bx:
            self._poly(cam, [(bx, ay, z), (bx, by, z), (bx, by, tz), (bx, ay, tz)], s3.blend(col, BG, 0.45))
        if pz > tz:
            self._poly(cam, [(ax, ay, tz), (bx, ay, tz), (bx, by, tz), (ax, by, tz)], col)

    def _car(self, cam, x, y, along_x, col):
        long, wide = 2.6, 1.5
        sx, sy = (long, wide) if along_x else (wide, long)
        for k in (-0.8, 0.8):                        # wheels, on the camera's side
            wx, wy = (x + k, y - wide / 2) if along_x else (x + wide / 2, y + k)
            self._box(cam, wx, wy, 0.0, 0.5 if along_x else 0.2, 0.2 if along_x else 0.5, 0.45, "#0b0d10")
        self._box(cam, x, y, 0.2, sx, sy, 0.65, col)
        self._box(cam, x, y, 0.85, sx * (0.55 if along_x else 0.9), sy * (0.9 if along_x else 0.55),
                  0.55, s3.blend(col, "#ffffff", 0.45))

    def _ambulance(self, cam, x, y, along_x):
        sx, sy = (3.2, 1.7) if along_x else (1.7, 3.2)
        self._box(cam, x, y, 0.2, sx, sy, 1.3, "#f4f6f8")
        self._box(cam, x, y, 0.7, sx + 0.05, sy + 0.05, 0.3, "#d93636")
        flash = int(time.monotonic() * 6) % 2
        self._box(cam, x, y, 1.5, 0.7, 0.7, 0.35, "#3b82ff" if flash else "#ff3b3b")

    def _building(self, cam, x, y, sx, sy, tall, col):
        self._box(cam, x, y, 0.0, sx, sy, tall, col)

    def _tree(self, cam, x, y):
        self._box(cam, x, y, 0.0, 0.35, 0.35, 1.2, "#6b4a2f")
        self._box(cam, x, y, 1.2, 1.6, 1.6, 1.3, "#3f7d45")
        self._box(cam, x, y, 2.5, 0.9, 0.9, 0.8, "#4f9455")

    def _walker(self, cam, x, y, col, step):
        swing = 0.18 * step
        self._box(cam, x - swing, y - 0.1, 0.0, 0.16, 0.16, 0.7, "#8a93a0")
        self._box(cam, x + swing, y + 0.1, 0.0, 0.16, 0.16, 0.7, "#8a93a0")
        self._box(cam, x, y, 0.7, 0.35, 0.45, 0.65, col)
        self._box(cam, x, y, 1.4, 0.3, 0.3, 0.3, "#f2c9a0")

    def _light(self, cam, x, y, lit, colours="RYG"):
        self._box(cam, x, y, 0.0, 0.18, 0.18, 2.6, "#6b7480")
        self._box(cam, x, y, 2.6, 0.6, 0.6, 0.65 * len(colours), "#12161c")
        for i, k in enumerate(colours):
            z = 2.6 + 0.65 * (len(colours) - 1 - i) + 0.1
            self._box(cam, x, y - 0.33, z, 0.45, 0.04, 0.45, LAMP[k] if k == lit else LAMP_OFF)

    def _walk_sign(self, cam, x, y, lit):
        """Low, with a figure on it - nothing like a car's tall three lamps:
        white = walk, amber = finish crossing, red = wait."""
        col = {"G": "#ffffff", "Y": WARN, "R": "#8c2f36"}[lit]
        self._box(cam, x, y, 0.0, 0.14, 0.14, 1.1, "#6b7480")
        self._box(cam, x, y, 1.1, 0.7, 0.2, 0.9, "#12161c")
        self._box(cam, x, y - 0.12, 1.72, 0.18, 0.04, 0.18, col)       # head
        self._box(cam, x, y - 0.12, 1.42, 0.34, 0.04, 0.28, col)       # body
        for k in (-0.1, 0.1):
            self._box(cam, x + k, y - 0.12, 1.18, 0.09, 0.04, 0.24, col)

    def _draw_scene(self, x0, y0, w, h, v, small_labels=False):
        c = self.c
        ph, rem_ds, q_ns, q_ew, q_ped, ped_req = v[3], v[4], v[5], v[6], v[7], v[8]
        ns_lit, ew_lit = lamps(ph, "ns"), lamps(ph, "ew")
        walk = v[14]
        walks = [walk_lamp(ph, walk, arm) for arm in range(4)]
        cam = self._camera(x0, y0, w, h)
        now = time.monotonic()

        hy = max(y0, min(y0 + h, cam.horizon_y()))
        c.create_rectangle(x0, y0, x0 + w, hy, fill="#16273d", outline="")
        c.create_rectangle(x0, hy, x0 + w, y0 + h, fill="#1f3326", outline="")
        far = 60.0
        self._ground(cam, -R, -far, R, far, ROAD_FILL3)
        self._ground(cam, -far, -R, far, R, ROAD_FILL3)
        lane = R / 2

        def flat(arm, u0, d0, u1, d1, fill):
            (ax, ay), (bx, by) = arm_xy(arm, u0, d0), arm_xy(arm, u1, d1)
            self._ground(cam, ax, ay, bx, by, fill)

        for arm in range(4):
            for i in range(11):                      # dashed centre lines
                flat(arm, -0.08, R + 5.0 + i * 4.0, 0.08, R + 7.0 + i * 4.0, "#c9b458")
            flat(arm, -R, R + 3.0, 0, R + 3.35, FG)    # stop line: always there, white
            zebra = {"G": GOOD, "Y": WARN, "R": "#aab2bd"}[walks[arm]]
            for i in range(8):                       # the crossing
                u = -R + 0.2 + i * (2 * R / 8)
                flat(arm, u, R + 0.4, u + R / 8, R + 2.6, zebra)

        things = []                                  # (x, y, draw): painted far first

        def add(x, y, fn, *args):
            things.append((x, y, lambda: fn(cam, *args)))

        def car(arm, d):
            x, y = arm_xy(arm, -lane, d)
            add(x, y, self._car, x, y, arm in (1, 3), NS_COL if arm in (0, 2) else EW_COL)

        def person(arm, u, d, col, step):
            x, y = arm_xy(arm, u, d)
            add(x, y, self._walker, x, y, col, step)

        self._advance(now)
        stride = 1 if int(now * 6) % 2 else -1
        for arm in range(4):
            for d in self.cars[arm]:
                car(arm, d)
            for i, left in enumerate(self.peds[arm]):   # waiting, or walking up
                person(arm, R + 0.7 + (i % 3) * 0.8 + left, R + 0.9 + (i // 3) * 0.9,
                       WARN if ped_req else "#d8dee9", stride if left else 0)

        for kind, arm, n, start in self.movers:
            k = (now - start) / CROSS_S[kind]
            if k > 1.0:
                continue
            k = max(0.0, k)
            if kind == "car":
                car(arm, STOP - k * (STOP + 30.0))
            else:
                person(arm, R + 0.7 - k * (2 * R + 3.0), R + 0.9 + (n % 3) * 0.6, GOOD, stride)

        for arm in range(4):                         # one head per approach
            x, y = arm_xy(arm, -R - 0.7, R + 3.4)
            add(x, y, self._light, x, y, ns_lit if arm in (0, 2) else ew_lit)
            x, y = arm_xy(arm, -R - 0.7, R + 0.5)    # and one walk signal per crossing
            add(x, y, self._walk_sign, x, y, walks[arm])

        for qx, qy, tall, col in ((-1, 1, 5.0, "#4a5468"), (1, 1, 3.5, "#5b4f5e"),
                                  (-1, -1, 2.0, "#4f5a52")):   # none on the near right
            add(qx * 13.0, qy * 13.0, self._building, qx * 13.0, qy * 13.0, 6.0, 6.0, tall, col)
        for qx in (-1, 1):
            for qy in (-1, 1):
                add(qx * 7.0, qy * 7.5, self._tree, qx * 7.0, qy * 7.5)

        # The ambulance waits at the head of its road, then drives through.
        amb = v[16]
        for arm, road in ((0, 1), (1, 2)):
            key = (arm, small_labels, v[1])
            if amb == road:
                t0 = self.amb_t.setdefault(key, now)
                green = (ns_lit if road == 1 else ew_lit) == "G"
                d = max(STOP, FAR - 22.0 * (now - t0))
                if green:
                    d = STOP - (now - t0) % 3.0 * 14.0
                x, y = arm_xy(arm, -lane, d)
                add(x, y, self._ambulance, x, y, arm in (1, 3))
            else:
                self.amb_t.pop(key, None)

        things.sort(key=lambda t: -cam.to_cam((t[0], t[1], 0.5))[2])
        for x, y, paint in things:
            if cam.to_cam((x, y, 0.5))[2] > 1.0:
                paint()

        if small_labels:
            col = GOOD if v[1] == 1 else WARN
            c.create_text(x0 + 10, y0 + 8, anchor="nw", fill=col, font=self.fnt(16, True),
                          text="ADAPTIVE" if v[1] == 1 else "FIXED")
            c.create_text(x0 + 10, y0 + 44, anchor="nw", fill=FG, font=self.fnt(12, True),
                          text=f"waiting now: {q_ns + q_ew + q_ped}")
            c.create_text(x0 + 10, y0 + 68, anchor="nw", fill=FG, font=self.fnt(12, True),
                          text=f"average wait: {v[9] / 1000:.1f} s")
            c.create_rectangle(x0, y0, x0 + w, y0 + h, outline=GRID)
            return
        if amb:
            c.create_text(x0 + w / 2, y0 + h - 12, anchor="s", fill=BAD, font=self.fnt(16, True),
                          text="AMBULANCE on " + ("N-S" if amb == 1 else "E-W") + " - priority green")
        big, small = self.fnt(15, True), self.fnt(10)
        title = {"o": "WHOLE JUNCTION", "c": "CARS VIEW", "p": "PEDESTRIAN VIEW"}[self.shot]
        c.create_text(x0 + 10, y0 + 8, anchor="nw", fill=FG, font=big, text=title)
        c.create_text(x0 + 10, y0 + 8 + big[1] * 2, anchor="nw", fill=DIM, font=small,
                      text="click here, then c / p / o")
        if self.shot == "p":
            road = "E-W road" if ph == 0 else "N-S road"
            word, col = {1: ("WALK: " + road, GOOD), 2: ("FINISH: " + road, WARN)}.get(
                walk if ph in (0, 3) else 0, ("DON'T WALK", BAD))
            lines = ((word, col, self.fnt(20, True)),
                     (f"{q_ped} waiting", FG, big),
                     (f"{v[15]} for E-W road, {q_ped - v[15]} for N-S road", DIM, small))
        else:
            lines = ((f"N-S cars  {q_ns}", NS_COL, big), (f"E-W cars  {q_ew}", EW_COL, big),
                     (f"people    {q_ped}", GOOD, big))
        y = y0 + 8
        for text, col, font in lines:
            c.create_text(x0 + w - 10, y, anchor="ne", fill=col, font=font, text=text)
            y += font[1] * 1.9
        c.create_rectangle(x0, y0, x0 + w, y0 + h, outline=GRID)

    def _draw_compare(self, mx, top, mw, box_h, v):
        """The project's question: does adaptive timing cut the average wait?"""
        c = self.c
        mode, avg_ms, max_ms, served, fix_ms, adp_ms = v[1], v[9], v[10], v[11], v[12], v[13]
        if self.split and self.twin is not None:      # both are running now
            other = self.twin[9]
            fix_ms, adp_ms = (avg_ms, other) if mode == 0 else (other, avg_ms)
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
