"""
real3d.py - the intersection in a native 3D window (Panda3D): lit, shadowed,
with modelled cars and people.  It only DRAWS: the traffic comes from fast.c,
over the same frames the station reads.

    sh real3d.sh                 builds fast.c, starts it and opens this

Keys: c cars, p people, o overview, drag to turn, wheel / - = to zoom;
      a mode, s pedestrian, arrows add cars / scenario, 1-5 demand, b restart,
      n / w ambulance.
"""

import math
import random
import socket
import sys
import time
from pathlib import Path

from direct.showbase.ShowBase import ShowBase
from panda3d.core import (AntialiasAttrib, CardMaker, LineSegs, PNMImage, SamplerState, Texture, DirectionalLight, Geom, GeomNode,
                          GeomTriangles, GeomVertexData, GeomVertexFormat, GeomVertexWriter,
                          NodePath, Shader, TextNode, Vec3, loadPrcFileData)

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "station"))
from views.l19_traffic import PHASES, R, STOP, FAR, CROSS_S, Traffic, arm_xy, lamps, walk_lamp  # noqa: E402


# ---- the light --------------------------------------------------------------
# Panda3D's automatic shader cannot cast shadows on a Mac, so: our own.  One
# sun with a soft shadow map, and a sky/ground ambient so shade is not flat.

VERT = """#version 330
uniform mat4 p3d_ModelViewProjectionMatrix, p3d_ModelViewMatrix, p3d_ModelMatrix;
uniform mat3 p3d_NormalMatrix;
uniform vec4 p3d_ColorScale;
uniform struct { vec4 color; vec4 position; sampler2DShadow shadowMap; mat4 shadowViewMatrix; } p3d_LightSource[1];
in vec4 p3d_Vertex, p3d_Color;
in vec3 p3d_Normal;
out vec3 normal;
out vec4 colour, shade;
out float up;
void main() {
    gl_Position = p3d_ModelViewProjectionMatrix * p3d_Vertex;
    normal = normalize(p3d_NormalMatrix * p3d_Normal);
    up = normalize(mat3(p3d_ModelMatrix) * p3d_Normal).z;
    vec4 view = p3d_ModelViewMatrix * p3d_Vertex;
    shade = p3d_LightSource[0].shadowViewMatrix * (view + vec4(normal * 0.06, 0.0));
    colour = p3d_Color * p3d_ColorScale;
}
"""
FRAG = """#version 330
uniform struct { vec4 color; vec4 position; sampler2DShadow shadowMap; mat4 shadowViewMatrix; } p3d_LightSource[1];
in vec3 normal;
in vec4 colour, shade;
in float up;
out vec4 frag;
void main() {
    float sun = max(dot(normalize(normal), normalize(p3d_LightSource[0].position.xyz)), 0.0);
    vec2 texel = 1.0 / vec2(textureSize(p3d_LightSource[0].shadowMap, 0));
    float open_ = 0.0;
    for (int x = -2; x <= 2; x++)
        for (int y = -2; y <= 2; y++)
            open_ += textureProj(p3d_LightSource[0].shadowMap,
                                 shade + vec4(vec2(x, y) * texel * shade.w, -0.0006 * shade.w, 0.0));
    open_ /= 25.0;
    vec3 ambient = mix(vec3(0.34, 0.32, 0.30), vec3(0.50, 0.57, 0.70), up * 0.5 + 0.5);
    frag = vec4(colour.rgb * (ambient + p3d_LightSource[0].color.rgb * sun * open_), colour.a);
}
"""


# ---- meshes -----------------------------------------------------------------

def rgb(h):
    return (int(h[1:3], 16) / 255, int(h[3:5], 16) / 255, int(h[5:7], 16) / 255, 1)


def mesh(tris, colour, name="m"):
    """tris: a list of ((point, normal), (point, normal), (point, normal))."""
    data = GeomVertexData(name, GeomVertexFormat.getV3n3(), Geom.UHStatic)
    vw, nw = GeomVertexWriter(data, "vertex"), GeomVertexWriter(data, "normal")
    prim = GeomTriangles(Geom.UHStatic)
    for i, tri in enumerate(tris):
        for p, n in tri:
            vw.addData3(*p)
            nw.addData3(*n)
        prim.addVertices(3 * i, 3 * i + 1, 3 * i + 2)
    geom = Geom(data)
    geom.addPrimitive(prim)
    node = GeomNode(name)
    node.addGeom(geom)
    np = NodePath(node)
    np.setColor(*rgb(colour))
    np.setTwoSided(True)
    return np


def flat_tri(a, b, c):
    n = (Vec3(*b) - Vec3(*a)).cross(Vec3(*c) - Vec3(*a))
    n.normalize()
    return ((a, n), (b, n), (c, n))


def quad(a, b, c, d):
    return [flat_tri(a, b, c), flat_tri(a, c, d)]


def box(sx, sy, sz, colour):
    x, y = sx / 2, sy / 2
    p = [(-x, -y, 0), (x, -y, 0), (x, y, 0), (-x, y, 0), (-x, -y, sz), (x, -y, sz), (x, y, sz), (-x, y, sz)]
    faces = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))
    return mesh([t for f in faces for t in quad(*(p[i] for i in f))], colour)


def tube(r0, r1, height, colour, n=16):
    """A smooth upright cylinder or cone, capped."""
    tris = []
    for i in range(n):
        a, b = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n
        na, nb = (math.cos(a), math.sin(a), 0), (math.cos(b), math.sin(b), 0)
        p0, p1 = (r0 * na[0], r0 * na[1], 0), (r0 * nb[0], r0 * nb[1], 0)
        q0, q1 = (r1 * na[0], r1 * na[1], height), (r1 * nb[0], r1 * nb[1], height)
        tris += [((p0, na), (p1, nb), (q1, nb)), ((p0, na), (q1, nb), (q0, na))]
        tris += [flat_tri((0, 0, height), q0, q1), flat_tri((0, 0, 0), p1, p0)]
    return mesh(tris, colour)


def ball(r, colour, n=12):
    def at(i, j):
        th, ph = math.pi * j / n - math.pi / 2, 2 * math.pi * i / (2 * n)
        v = (math.cos(th) * math.cos(ph), math.cos(th) * math.sin(ph), math.sin(th))
        return (r * v[0], r * v[1], r * v[2]), v
    tris = []
    for i in range(2 * n):
        for j in range(n):
            a, b, c, d = at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)
            tris += [(a, b, c), (a, c, d)]
    return mesh(tris, colour)


def loft(sections, colour):
    """A car-body shell.  sections: (y, z_bottom, z_top, half_width) from back
    to front; each cross-section has chamfered shoulders so light rolls off."""
    def ring(y, zb, zt, w):
        c = min(0.14, (zt - zb) * 0.4, w * 0.4)
        return [(-w + c, y, zb), (w - c, y, zb), (w, y, zb + c), (w, y, zt - c),
                (w - c, y, zt), (-w + c, y, zt), (-w, y, zt - c), (-w, y, zb + c)]
    rings = [ring(*s) for s in sections]
    tris = []
    for a, b in zip(rings, rings[1:]):
        for i in range(8):
            j = (i + 1) % 8
            tris += quad(a[i], a[j], b[j], b[i])
    for end in (rings[0], rings[-1]):
        for i in range(1, 7):
            tris.append(flat_tri(end[0], end[i], end[i + 1]))
    return mesh(tris, colour)


def put(parent, np, x=0.0, y=0.0, z=0.0, h=0.0, p=0.0, r=0.0):
    np.reparentTo(parent)
    np.setPos(x, y, z)
    np.setHpr(h, p, r)
    return np


def glow(np):
    np.setLightOff()
    np.setShaderOff()
    return np


# ---- models -----------------------------------------------------------------

def make_wheel(parent, x, y):
    hub = parent.attachNewNode("wheel")
    hub.setPos(x, y, 0.34)
    put(hub, tube(0.34, 0.34, 0.24, "#15161a", 20), -0.12, r=90)
    put(hub, tube(0.19, 0.19, 0.26, "#b9c0c9", 10), -0.13, r=90)
    put(hub, box(0.27, 0.06, 0.34, "#6d747d"), 0, 0, -0.17)       # a spoke: shows spin
    return hub


def make_car(paint):
    root = NodePath("car")
    car = root.attachNewNode("shape")
    car.setScale(0.9)
    body = loft([(-1.62, 0.42, 0.78, 0.70), (-1.45, 0.30, 0.96, 0.80), (-0.9, 0.27, 1.00, 0.83),
                 (0.55, 0.27, 0.95, 0.83), (1.25, 0.30, 0.82, 0.80), (1.62, 0.40, 0.62, 0.68)], paint)
    body.reparentTo(car)
    loft([(-1.15, 0.92, 0.99, 0.72), (-0.72, 0.94, 1.45, 0.66), (0.18, 0.94, 1.47, 0.66),
          (0.82, 0.90, 0.97, 0.72)], "#243447").reparentTo(car)                    # glass
    loft([(-0.74, 1.41, 1.50, 0.665), (0.19, 1.43, 1.52, 0.665)], paint).reparentTo(car)  # roof
    for x in (-0.5, 0.5):
        put(car, glow(box(0.30, 0.06, 0.13, "#fff6cf")), x, 1.62, 0.52)            # headlamps
    root.setPythonTag("tail", [put(car, glow(box(0.32, 0.06, 0.13, "#ff2a2a")), x, -1.63, 0.62)
                              for x in (-0.5, 0.5)])
    root.setPythonTag("wheels", [make_wheel(car, x, y) for x in (-0.78, 0.78) for y in (-1.05, 1.05)])
    return root


def make_ambulance():
    a = NodePath("ambulance")
    loft([(-1.9, 0.35, 2.0, 0.95), (0.7, 0.35, 2.0, 0.95)], "#f5f7fa").reparentTo(a)
    loft([(0.7, 0.35, 1.75, 0.93), (1.35, 0.35, 1.7, 0.90), (1.95, 0.45, 0.95, 0.82)], "#f5f7fa").reparentTo(a)
    put(a, box(1.7, 0.5, 0.5, "#243447"), 0, 1.35, 1.15)
    put(a, box(1.94, 2.62, 0.28, "#d62f2f"), 0, -0.6, 0.9)
    for x, col in ((-0.35, "#2f6bff"), (0.35, "#ff2a2a")):
        put(a, glow(box(0.55, 0.3, 0.22, col)), x, 0.3, 2.0).setName("lamp")
    a.setPythonTag("wheels", [make_wheel(a, x, y) for x in (-0.9, 0.9) for y in (-1.2, 1.25)])
    return a


def make_person(rng):
    person = NodePath("person")
    shirt = rng.choice(("#d9534f", "#3f7fd0", "#e0a030", "#3fa56b", "#8e5bbd", "#e8e4da"))
    skin = rng.choice(("#f1c7a0", "#d9a06f", "#a8714a", "#7d5236"))
    trousers = rng.choice(("#2d3646", "#4a4038", "#37506b", "#222222"))
    limbs = []
    for x, length, z, col, r in ((-0.11, 0.78, 0.82, trousers, 0.09), (0.11, 0.78, 0.82, trousers, 0.09),
                                 (-0.29, 0.62, 1.40, shirt, 0.065), (0.29, 0.62, 1.40, shirt, 0.065)):
        joint = person.attachNewNode("joint")
        joint.setPos(x, 0, z)
        put(joint, tube(r * 0.8, r, length, col, 8), z=-length)
        put(joint, ball(r * 0.9, skin if z > 1 else "#15161a", 6), z=-length)
        limbs.append(joint)
    put(person, tube(0.17, 0.22, 0.65, shirt, 12), z=0.80).setSy(0.65)
    put(person, ball(0.215, shirt, 8), z=1.44).setScale(1, 0.65, 0.5)
    put(person, ball(0.16, skin), z=1.68)
    put(person, ball(0.168, rng.choice(("#2a1c12", "#111111", "#7a5226")), 8), y=-0.02, z=1.72)
    person.setPythonTag("limbs", limbs)
    return person


def swing(person, phase, amount):
    left, right, left_arm, right_arm = person.getPythonTag("limbs")
    a = math.sin(phase) * 32 * amount
    left.setP(a)
    right.setP(-a)
    left_arm.setP(-a * 0.8)
    right_arm.setP(a * 0.8)


def make_tree(rng):
    tree = NodePath("tree")
    put(tree, tube(0.22, 0.15, 1.8, "#5f4330", 10))
    green = rng.choice(("#3f7d3f", "#4c8f45", "#356b3a"))
    for x, y, z, r in ((0, 0, 2.6, 1.15), (0.6, 0.2, 2.3, 0.8), (-0.55, -0.3, 2.35, 0.75), (0.1, -0.1, 3.4, 0.75)):
        put(tree, ball(r, green, 9), x, y, z)
    return tree


def make_building(w, d, h, colour, rng):
    b = NodePath("building")
    put(b, box(w, d, h, colour))
    put(b, box(w + 0.4, d + 0.4, 0.35, "#3b3f47"), z=h)
    floors, per_w, per_d = int(h // 2), int(w // 1.7), int(d // 1.7)
    for f in range(floors):
        z = 0.7 + f * 2.0
        for i in range(per_w):
            x = -w / 2 + (i + 0.5) * w / per_w
            for side in (-1, 1):
                lit = rng.random() < 0.25
                win = box(0.9, 0.08, 1.1, "#ffd98a" if lit else "#5d7894")
                put(b, glow(win) if lit else win, x, side * (d / 2 + 0.02), z)
        for i in range(per_d):
            y = -d / 2 + (i + 0.5) * d / per_d
            for side in (-1, 1):
                put(b, box(0.08, 0.9, 1.1, "#5d7894"), side * (w / 2 + 0.02), y, z)
    return b


def make_signal(tall):
    """A signal head facing -y.  Returns (node, [lamp nodes], their colours)."""
    pole = NodePath("signal")
    cols = ("#ff2d2d", "#ffb020", "#22e06a") if tall else ("#ff3b3b", "#ffffff")
    height = 3.3 if tall else 2.0
    put(pole, tube(0.1, 0.08, height, "#555c66", 10))
    n = len(cols)
    put(pole, box(0.55, 0.32, 0.48 * n + 0.12, "#14171c"), z=height)
    lamps_ = []
    for i in range(n):
        z = height + 0.06 + 0.48 * (n - 1 - i) + 0.24
        lamp = pole.attachNewNode("lamp")
        for side in (-1, 1):                  # both faces, so no camera sees a blank
            face = glow(ball(0.18, "#ffffff", 8))
            put(lamp, face, y=side * 0.17).setSy(0.45)
            face.clearColor()
            put(pole, box(0.46, 0.2, 0.05, "#14171c"), y=side * 0.23, z=z + 0.2)   # hood
        lamp.setZ(z)
        lamps_.append(lamp)
    return pole, lamps_, cols


def set_lamp(signal, index):
    _, lamps_, cols = signal
    for i, lamp in enumerate(lamps_):
        c = rgb(cols[i])
        k = 1.0 if i == index else 0.16
        lamp.setColor(c[0] * k, c[1] * k, c[2] * k, 1)


# ---- the traffic data -------------------------------------------------------

WHITE, GREY, DARK = (1, 1, 1, 1), (0.66, 0.70, 0.76, 1), (0.05, 0.07, 0.10, 1)
GREEN, AMBER, RED = (0.60, 0.83, 0.42, 1), (1.0, 0.71, 0.33, 1), (0.94, 0.44, 0.47, 1)
BLUE, PURPLE = (0.37, 0.77, 1.0, 1), (0.78, 0.57, 0.92, 1)
PANEL = (0.05, 0.07, 0.10, 0.74)


class _NoCanvas:
    def winfo_width(self):
        return 800

    def winfo_height(self):
        return 600


class Board:
    """fast.c over TCP, and the station view's own queue bookkeeping."""

    def __init__(self, port=4001):
        self.sock = socket.create_connection(("localhost", port), timeout=3)
        self.sock.setblocking(False)
        self.buf = b""
        self.view = Traffic(_NoCanvas(), None)
        self.last = 0.0
        self.fb = [bytearray(128) for _ in range(8)]
        self.fb_dirty = True

    def poll(self):
        try:
            while True:
                data = self.sock.recv(65536)
                if not data:
                    break
                self.buf += data
        except (BlockingIOError, OSError):
            pass
        *lines, self.buf = self.buf.split(b"\n")
        for raw in lines:
            line = raw.decode(errors="replace").strip()
            if line.startswith("$TRAF,") and "*" in line:
                self.view.frame("TRAF", line[1:].split("*")[0].split(",")[1:], time.monotonic())
                self.last = time.monotonic()
            elif line.startswith("$FB,") and "*" in line:
                f = line[1:].split("*")[0].split(",")
                try:
                    page, col, data = int(f[1]), int(f[2]), bytes.fromhex(f[3])
                    self.fb[page][col:col + len(data)] = data
                    self.fb_dirty = True
                except (ValueError, IndexError):
                    pass

    def line(self, text):
        try:
            self.sock.sendall((text + "\r\n").encode())
        except OSError:
            pass

    def key(self, name, down):
        self.line(frame_line(f"KEY,{name},{1 if down else 0}"))


def frame_line(body):
    cs = 0
    for ch in body.encode():
        cs ^= ch
    return f"${body}*{cs:02X}"


SCENARIO_NAMES = ("BALANCED", "BUSY N-S", "PED HEAVY", "RUSH HOUR")


# ---- the window --------------------------------------------------------------

#          heading, pitch, distance, look-at
SHOTS = {"o": (-28.0, 31.0, 46.0, (0.0, 0.0, 0.0)),
         "c": (-52.0, 27.0, 27.0, (-3.0, 4.0, 0.5)),
         "p": (-6.0, 17.0, 23.0, (0.0, -3.0, 1.0))}
CAR_PAINT = {0: "#3d9bff", 2: "#e8edf3", 1: "#b06cff", 3: "#ff5a4d"}


class Junction(ShowBase):
    def __init__(self, board):
        super().__init__()
        self.board = board
        self.disableMouse()
        self.setBackgroundColor(0.56, 0.72, 0.90, 1)
        self.camLens.setFov(48)
        self.render.setAntialias(AntialiasAttrib.MMultisample)
        self.rng = random.Random(3)
        self.shot, self.goal = "o", list(SHOTS["o"][:3]) + list(SHOTS["o"][3])
        self.now_cam = list(self.goal)
        self.drag = None
        self._lights()
        self._street()
        self._actors()
        self._hud()
        self._keys()
        self.taskMgr.add(self._tick, "tick")

    def _lights(self):
        sun = DirectionalLight("sun")
        sun.setColor((0.78, 0.70, 0.58, 1))
        sun.setShadowCaster(True, 4096, 4096)
        sun.getLens().setFilmSize(95, 95)
        sun.getLens().setNearFar(10, 160)
        node = self.render.attachNewNode(sun)
        node.setPos(38, -22, 46)
        node.lookAt(0, 0, 0)
        self.render.setLight(node)
        self.render.setShader(Shader.make(Shader.SL_GLSL, VERT, FRAG))

    def _slab(self, arm, u0, d0, u1, d1, z, colour, thick=0.02):
        (ax, ay), (bx, by) = arm_xy(arm, u0, d0), arm_xy(arm, u1, d1)
        put(self.static, box(abs(bx - ax), abs(by - ay), thick, colour), (ax + bx) / 2, (ay + by) / 2, z)

    def _street(self):
        self.static = self.render.attachNewNode("static")
        put(self.static, box(260, 260, 0.1, "#5c7f4a"), z=-0.14)
        put(self.static, box(2 * R, 120, 0.04, "#34373d"), z=-0.04)
        put(self.static, box(120, 2 * R, 0.035, "#34373d"), z=-0.037)
        for arm in range(4):
            for side in (-1, 1):                                     # pavements
                self._slab(arm, side * R, R, side * (R + 3.0), 60, -0.04, "#a9a59c", 0.2)
                self._slab(arm, side * R, R, side * (R + 0.2), 60, -0.04, "#d8d5cd", 0.22)
            for u in (-0.16, 0.08):                                  # double yellow
                self._slab(arm, u, R + 3.7, u + 0.08, 60, 0.0, "#e0b52c")
            self._slab(arm, -R, R + 3.0, -0.2, R + 3.35, 0.0, "#f2f2f2")      # stop line
            for i in range(8):                                       # crossing
                u = -R + 0.2 + i * (2 * R / 8)
                self._slab(arm, u, R + 0.4, u + R / 8, R + 2.6, 0.005, "#ececec")
        for qx in (-1, 1):
            for qy in (-1, 1):
                for i, (x, y) in enumerate(((13, 13), (23, 12), (12, 24))):
                    if (qx, qy) == (1, -1):
                        continue                                     # the camera's corner stays open
                    h = self.rng.choice((6.0, 8.0, 10.0, 12.0) if qy > 0 else (4.0, 6.0))
                    colour = self.rng.choice(("#b5654a", "#c9b48f", "#8795a8", "#a8736b", "#d0cabd"))
                    put(self.static, make_building(7.0, 7.0, h, colour, self.rng), qx * x, qy * y)
                for d in (9.0, 18.0, 27.0, 36.0):
                    put(self.static, make_tree(self.rng), qx * (R + 2.2), qy * d)
                    put(self.static, make_tree(self.rng), qx * (d + 4.5), qy * (R + 2.2))
                lamp = self.static.attachNewNode("streetlight")
                lamp.setPos(qx * (R + 2.4), qy * (R + 2.4), 0)
                put(lamp, tube(0.11, 0.07, 5.2, "#3d434c", 10))
                put(lamp, glow(ball(0.28, "#fff1c2", 8)), z=5.25)
        self.static.flattenStrong()

    def _actors(self):
        self.car_pool = {arm: [make_car(CAR_PAINT[arm]) for _ in range(22)] for arm in range(4)}
        self.ped_pool = [make_person(self.rng) for _ in range(48)]
        self.amb = make_ambulance()
        self.amb_t = None
        for np in [c for pool in self.car_pool.values() for c in pool] + self.ped_pool + [self.amb]:
            np.reparentTo(self.render)
            np.hide()
        self.heads, self.walk_heads = [], []
        for arm in range(4):
            head = (0.0, 90.0, 180.0, -90.0)[(arm + 2) % 4]
            sig = make_signal(True)
            x, y = arm_xy(arm, -R - 0.7, R + 3.4)
            put(self.render, sig[0], x, y, h=(180.0, -90.0, 0.0, 90.0)[arm] + 180.0)
            self.heads.append(sig)
            walk = make_signal(False)
            x, y = arm_xy(arm, -R - 0.7, R + 0.5)
            put(self.render, walk[0], x, y, h=head if arm in (1, 3) else 0.0)
            self.walk_heads.append(walk)

    # ---- the station's layout, round the 3D scene --------------------------
    # Header across the top, the scene below it, the board's OLED in the top
    # right corner with the comparison under it, two wide charts at the bottom.

    def _hud(self):
        self.setBackgroundColor(*DARK)
        self.scene_dr = self.camNode.getDisplayRegion(0)
        self.scene_dr.setClearColorActive(True)
        self.scene_dr.setClearColor((0.56, 0.72, 0.90, 1))
        self.oled_img = PNMImage(128, 64)
        self.oled_tex = Texture("oled")
        self.oled_tex.setMagfilter(SamplerState.FT_nearest)
        self.oled_tex.setMinfilter(SamplerState.FT_nearest)
        self.oled_tex.load(self.oled_img)
        self.hud = None
        self.show_metrics = True
        self.metrics_t = 0.0
        self.beat_t = 0.0

    def _metrics_key(self):
        self.show_metrics = not self.show_metrics
        self.metrics_t = 0.0

    def _oled(self, now):
        if now - self.beat_t > 1.0:                 # ask the board for its screen
            self.beat_t = now
            self.board.line(frame_line("MIRROR,1"))
        if not self.board.fb_dirty:
            return
        self.board.fb_dirty = False
        for page, row in enumerate(self.board.fb):
            for x, bits in enumerate(row):
                for bit in range(8):
                    on = bits >> bit & 1
                    self.oled_img.setXel(x, page * 8 + bit, *((0.75, 0.95, 1.0) if on else (0, 0, 0)))
        self.oled_tex.load(self.oled_img)

    def _card(self, x, y, w, h, colour, texture=None):
        """A rectangle in window pixels, (x, y) its top-left corner."""
        cm = CardMaker("card")
        cm.setFrame(x, x + w, -(y + h), -y)
        np = self.hud.attachNewNode(cm.generate())
        if texture:
            np.setTexture(texture)
        else:
            np.setColor(*colour)
        np.setBin("fixed", self.order)
        self.order += 1
        np.setDepthTest(False)
        np.setTransparency(True)
        return np

    def _text(self, x, y, string, size=14, colour=WHITE, align=TextNode.ALeft):
        node = TextNode("t")
        node.setText(string)
        node.setTextColor(*colour)
        node.setAlign(align)
        np = self.hud.attachNewNode(node)
        np.setScale(size * self.k)
        np.setPos(x, 0, -(y + size * self.k * 0.8))
        np.setBin("fixed", self.order)
        self.order += 1
        np.setDepthTest(False)

    def _draw_hud(self, now, v):
        """Rebuilt ten times a second."""
        if now - self.metrics_t < 0.1:
            return
        self.metrics_t = now
        if self.hud:
            self.hud.removeNode()
        self.hud = self.pixel2d.attachNewNode("hud")
        self.order = 10
        W, H = self.win.getXSize(), self.win.getYSize()
        k = self.k = max(0.7, min(W / 1440.0, H / 860.0))
        pad, head, foot = 10 * k, 82 * k, 24 * k
        side = W * 0.29 if self.show_metrics else 0.0
        charts = H * 0.22 if self.show_metrics else 0.0
        scene_w = W - side - (3 if self.show_metrics else 2) * pad
        scene_h = H - head - charts - foot - (2 if self.show_metrics else 1) * pad
        self.scene_dr.setDimensions(pad / W, (pad + scene_w) / W,
                                    1 - (head + scene_h) / H, 1 - head / H)
        self.camLens.setAspectRatio(scene_w / scene_h)

        ms, mode, scen, ph, rem = v[0], v[1], v[2], v[3], v[4]
        avg, worst, served, fix, adp = v[9], v[10], v[11], v[12], v[13]
        # header: mode chip, scenario, phase with its countdown bar
        self._card(pad, pad, 190 * k, 44 * k, GREEN if mode == 1 else AMBER)
        self._text(pad + 95 * k, pad + 9 * k, "ADAPTIVE" if mode == 1 else "FIXED", 26, DARK, TextNode.ACenter)
        self._text(pad, 60 * k, "signal timing (press a)", 12, GREY)
        self._text(215 * k, pad, f"traffic: {SCENARIO_NAMES[scen]}", 19)
        self._text(215 * k, 42 * k, "(press down to change)", 12, GREY)
        px, pw = W * 0.45, W - W * 0.45 - pad
        name, why, key = PHASES[ph]
        colour = {"ns": BLUE, "ew": PURPLE, "red": RED}[key]
        self._text(px, pad, name, 20, colour)
        self._text(px + pw, pad, f"{(rem + 9) // 10} s left", 19, WHITE, TextNode.ARight)
        if (mode, scen, ph) != getattr(self, "ph_key", None) or ms < self.ph_ms:
            self.ph_key, self.ph_ms = (mode, scen, ph), ms
        total = rem + max(1, (ms - self.ph_ms) // 100)
        self._card(px, 40 * k, pw, 9 * k, (1, 1, 1, 0.10))
        self._card(px, 40 * k, pw * min(1.0, rem / total), 9 * k, colour)
        self._text(px, 57 * k, why, 12, GREY)
        self._text(px + pw, 57 * k, f"t = {ms / 1000:.0f} s", 12, GREY, TextNode.ARight)
        stale = now - self.board.last > 2.0
        self._text(pad, H - foot + 3 * k, "NO DATA - did fast mode stop?" if stale else
                   "FAST MODE - traffic code on this PC, not the board", 13, RED if stale else AMBER)
        self._text(W - pad, H - foot + 3 * k, "c cars  p people  o overview  m panels  drag/scroll  |  a s b  "
                   "arrows  1-5  n/w ambulance", 12, GREY, TextNode.ARight)
        if v[16]:
            self._text(pad + scene_w / 2, head + scene_h - 40 * k,
                       "AMBULANCE on " + ("N-S" if v[16] == 1 else "E-W"), 26, RED, TextNode.ACenter)
        if not self.show_metrics:
            return

        # right column: the OLED in the corner, then the comparison
        x, w = W - side - pad, side
        oled_h = (w - 12 * k) / 2
        self._card(x, head, w, oled_h + 34 * k, PANEL)
        self._text(x + 8 * k, head + 6 * k, "board OLED (128 x 64)", 13, GREY)
        self._card(x + 6 * k, head + 28 * k, w - 12 * k, oled_h, WHITE, self.oled_tex)
        y = head + oled_h + 34 * k + pad
        self._card(x, y, w, H - foot - y, PANEL)
        x, w = x + 12 * k, w - 24 * k
        self._text(x, y + 8 * k, "Average wait per person", 17)
        self._text(x, y + 32 * k, "same random traffic - lower is better", 11, GREY)
        y += 52 * k
        top = max(fix, adp, 1)
        for label, value, col, running in (("FIXED", fix, AMBER, mode == 0), ("ADAPTIVE", adp, GREEN, mode == 1)):
            self._text(x, y, label + ("   < running now" if running else ""), 14, col)
            self._card(x, y + 19 * k, w, 26 * k, (1, 1, 1, 0.08))
            if value:
                self._card(x, y + 19 * k, w * value / top, 26 * k, col)
                self._text(x + 6 * k, y + 23 * k, f"{value / 1000:.1f} s", 18, DARK)
            else:
                self._text(x + 6 * k, y + 25 * k, "press a to measure this mode", 12, GREY)
            y += 52 * k
        if fix and adp:
            pct = (fix - adp) * 100.0 / fix
            self._text(x, y, f"adaptive waits are {abs(pct):.0f} % {'shorter' if pct >= 0 else 'LONGER'}",
                       15, GREEN if pct >= 0 else RED)
        self._text(x, y + 21 * k, "fair only after 60 s of each mode", 11, AMBER)
        y += 42 * k
        for label, value in (("longest wait so far", f"{worst / 1000:.1f} s"),
                             ("served (cars + people)", f"{served}"),
                             ("waiting N-S / E-W / ped", f"{v[5]} / {v[6]} / {v[7]}"),
                             ("this run's average", f"{avg / 1000:.1f} s")):
            if y + 16 * k > H - foot:
                break
            self._text(x, y, label, 13, GREY)
            self._text(x + w, y, value, 13, WHITE, TextNode.ARight)
            y += 20 * k

        # bottom: the two strip charts
        view = self.board.view
        cw = (scene_w - pad) / 2
        cy = head + scene_h + pad
        self._chart(pad, cy, cw, charts, view.wait_strip, "wait (s), last 60 s", (WHITE, RED), now)
        self._chart(2 * pad + cw, cy, cw, charts, view.queue_strip, "queues, last 60 s",
                    (BLUE, PURPLE, GREEN), now)

    def _chart(self, x, y, w, h, strip, title, colours, now):
        k = self.k
        self._card(x, y, w, h, PANEL)
        data = [[(t, value) for t, value in strip.data[n] if now - t <= strip.span] for n in strip.names]
        high = max([value for pts in data for _, value in pts] + [1])
        self._text(x + w / 2, y + 5 * k, title, 13, WHITE, TextNode.ACenter)
        self._text(x + 6 * k, y + 5 * k, f"{high:.0f}", 12, GREY)
        self._text(x + 6 * k, y + h - 18 * k, "0", 12, GREY)
        top, bottom = y + 26 * k, y + h - 24 * k
        lines = LineSegs()
        lines.setThickness(2.5)
        for pts, col in zip(data, colours):
            lines.setColor(*col)
            for i, (t, value) in enumerate(pts):
                px = x + w - 6 * k - (now - t) / strip.span * (w - 30 * k)
                pz = -(bottom - value / high * (bottom - top))
                lines.drawTo(px, 0, pz) if i else lines.moveTo(px, 0, pz)
        np = self.hud.attachNewNode(lines.create())
        np.setBin("fixed", self.order)
        self.order += 1
        np.setDepthTest(False)
        right = x + w - 8 * k
        for name, pts, col in reversed(list(zip(strip.names, data, colours))):
            label = name + (f" {pts[-1][1]:.0f}" if pts else "")
            self._text(right, y + h - 18 * k, label, 12, col, TextNode.ARight)
            right -= (len(label) + 2) * 7 * k

    def _keys(self):
        for k in SHOTS:
            self.accept(k, self._view, [k])
        for k, name in (("a", "a"), ("b", "b"), ("s", "s"), ("arrow_up", "UP"), ("arrow_down", "DOWN"),
                        ("arrow_right", "RIGHT"), ("arrow_left", "LEFT"), ("1", "1"), ("2", "2"),
                        ("3", "3"), ("4", "4"), ("5", "5")):
            self.accept(k, self.board.key, [name, True])
            self.accept(k + "-up", self.board.key, [name, False])
        self.accept("m", self._metrics_key)
        self.accept("n", self.board.line, ["emergency ns"])
        self.accept("w", self.board.line, ["emergency ew"])
        self.accept("wheel_up", self._zoom, [0.9])
        self.accept("wheel_down", self._zoom, [1.1])
        self.accept("=", self._zoom, [0.85])
        self.accept("-", self._zoom, [1.18])
        self.accept("mouse1", self._grab, [True])
        self.accept("mouse1-up", self._grab, [False])
        self.accept("escape", sys.exit)

    def _view(self, k):
        self.shot = k
        self.goal = list(SHOTS[k][:3]) + list(SHOTS[k][3])

    def _zoom(self, k):
        self.goal[2] = max(10.0, min(90.0, self.goal[2] * k))

    def _grab(self, down):
        self.drag = None
        if down and self.mouseWatcherNode.hasMouse():
            m = self.mouseWatcherNode.getMouse()
            self.drag = (m.x, m.y)

    def _camera(self, dt):
        if self.drag and self.mouseWatcherNode.hasMouse():
            m = self.mouseWatcherNode.getMouse()
            self.goal[0] -= (m.x - self.drag[0]) * 90.0
            self.goal[1] = max(6.0, min(80.0, self.goal[1] - (m.y - self.drag[1]) * 60.0))
            self.drag = (m.x, m.y)
        k = min(1.0, dt * 5.0)
        self.now_cam = [a + (b - a) * k for a, b in zip(self.now_cam, self.goal)]
        heading, pitch, dist, x, y, z = self.now_cam
        h, p = math.radians(heading), math.radians(pitch)
        self.camera.setPos(x - math.sin(h) * math.cos(p) * dist, y - math.cos(h) * math.cos(p) * dist,
                           z + math.sin(p) * dist)
        self.camera.lookAt(x, y, z)

    def _place_car(self, car, arm, d, braking):
        # make way: the ambulance's road pulls over to the kerb
        road = self.board.view.traf[16]
        pull = road and arm == (0 if road == 1 else 1)
        u = car.getPythonTag("u") if car.getPythonTag("u") is not None else -R / 2
        u += ((-R + 0.9 if pull else -R / 2) - u) * min(1.0, self.dt * 4.0)
        car.setPythonTag("u", u)
        x, y = arm_xy(arm, u, d)
        if not car.isHidden():
            moved = (Vec3(x, y, 0) - car.getPos()).length()
            if moved < 3.0:
                for wheel in car.getPythonTag("wheels"):
                    wheel.setP(wheel.getP() - math.degrees(moved / 0.34))
        car.setPos(x, y, 0)
        car.setH((180.0, -90.0, 0.0, 90.0)[arm])
        for tail in car.getPythonTag("tail"):
            tail.setColor(1, 0.12, 0.1, 1) if braking else tail.setColor(0.4, 0.05, 0.05, 1)
        car.show()

    def _draw_traffic(self, now):
        v, view = self.board.view.traf, self.board.view
        ph, walk = v[3], v[14]
        view._advance(now)
        for arm in range(4):
            line = view.cars[arm]
            used = 0
            lit = lamps(ph, "ns" if arm in (0, 2) else "ew")
            for d in line:
                self._place_car(self.car_pool[arm][used], arm, d, lit != "G")
                used += 1
            for kind, a, _, start in view.movers:
                k = (now - start) / CROSS_S["car"]
                if kind == "car" and a == arm and k <= 1.0 and used < len(self.car_pool[arm]):
                    k = max(0.0, k)                       # pulls away: slow, then faster
                    self._place_car(self.car_pool[arm][used], arm, STOP - k * k * (STOP + 40.0), False)
                    used += 1
            for car in self.car_pool[arm][used:]:
                car.hide()

        people = iter(self.ped_pool)

        def person(arm, u, d, moving, seed):
            np = next(people, None)
            if np is None:
                return
            x, y = arm_xy(arm, u, d)
            dx, dy = arm_xy(arm, -1.0, 0.0)
            np.setPos(x, y, 0.0 if abs(u) < R else 0.16)
            np.setH(math.degrees(math.atan2(-dx, dy)))
            swing(np, now * 9.0 + seed, 1.0 if moving else 0.0)
            np.show()

        for arm in range(4):
            for i, left in enumerate(view.peds[arm]):
                person(arm, R + 0.7 + (i % 3) * 0.8 + left, R + 0.9 + (i // 3) * 0.9, left > 0, i + arm * 2)
        for kind, arm, n, start in view.movers:
            k = (now - start) / CROSS_S["ped"]
            if kind == "ped" and k <= 1.0:
                person(arm, R + 0.7 - max(0.0, k) * (2 * R + 3.0), R + 0.9 + (n % 3) * 0.6, True, n)
        for np in people:
            np.hide()

        for arm in range(4):
            lit = lamps(ph, "ns" if arm in (0, 2) else "ew")
            set_lamp(self.heads[arm], "RYG".index(lit))
            w = walk_lamp(ph, walk, arm)
            blink = int(now * 4) % 2
            set_lamp(self.walk_heads[arm], 1 if w == "G" or (w == "Y" and blink) else -1 if w == "Y" else 0)

        self._draw_ambulance(now, v)

    def _draw_ambulance(self, now, v):
        road = v[16]
        if not road:
            self.amb.hide()
            self.amb_t = None
            return
        arm = 0 if road == 1 else 1
        if self.amb_t is None:
            self.amb_t = now
            self.amb_d = FAR
        green = lamps(v[3], "ns" if road == 1 else "ew") == "G"
        if green:
            self.amb_d -= 18.0 * self.dt
            if self.amb_d < -40.0:
                self.amb_d = FAR
        else:
            self.amb_d = max(STOP, self.amb_d - 20.0 * self.dt)
        x, y = arm_xy(arm, -1.05, self.amb_d)
        self.amb.setPos(x, y, 0.02)
        self.amb.setH((180.0, -90.0, 0.0, 90.0)[arm])
        flash = int(now * 6) % 2
        for i, lamp in enumerate(self.amb.findAllMatches("**/lamp")):
            lamp.setColorScale(1, 1, 1, 1) if i == flash else lamp.setColorScale(0.25, 0.25, 0.25, 1)
        self.amb.show()

    def _tick(self, task):
        now = time.monotonic()
        self.dt = min(0.1, globalClock.getDt())  # noqa: F821  (Panda3D builtin)
        self.board.poll()
        self._camera(self.dt)
        v = self.board.view.traf
        if v is None:
            return task.cont
        self._draw_traffic(now)
        self._oled(now)
        self._draw_hud(now, v)
        return task.cont


def main():
    shot = sys.argv[1] if len(sys.argv) > 1 else None
    loadPrcFileData("", "window-title SOC3050 Adaptive Traffic Intersection\nwin-size 1440 860\n"
                        "framebuffer-multisample 1\nmultisamples 4\nsync-video 1\ngl-version 3 2\n"
                        + ("window-type offscreen\n" if shot else ""))
    app = Junction(Board())
    if not shot:
        app.run()
        return
    for key, secs in (("o", 14.0), ("c", 3.0), ("p", 3.0)):       # test pictures
        app._view(key)
        end = time.time() + secs
        while time.time() < end:
            app.taskMgr.step()
            time.sleep(0.01)
        app.win.saveScreenshot(f"{shot}/real_{key}.png")


if __name__ == "__main__":
    main()
