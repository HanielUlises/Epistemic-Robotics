#!/usr/bin/env python3
# Copyright 2026 Haniel Ulises
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
The world of one run of the cleared zone.

    make_world.py --formulation F --behaviour still|walk|evader|gone --out DIR [--seed 0]
                  [--noise 0.01] [--rate 1.0] [--technician "x,y"]

Writes DIR/world.sdf, DIR/models/ and DIR/world.json. The hall is tools/layout.py's: two
machine cells behind guards, a hydraulic press with its blank line in the west one and an
articulated arm in the east one, the corridor and the cross aisle round them, a gate in the
south wall. The guards have a solid kick plate and are glazed above it; to a laser they are
the boxes of the layout. The fire doors are shut in the formulation `doors` and folded
against the wall otherwise. The robots are TurtleBot3 Waffles without their cameras, with
a 10 m laser of 720 rays and a tray of their colour, blue for a and amber for b. The
technician is Gazebo's walking actor in working clothes, with two cylinders for legs that the
lasers can see; where they stand is tools/technician.py's, by the behaviour and the seed, which perturbs
the robots' poses too, by up to 0.03 m and 3 degrees.
"""

import argparse
import json
import math
import os
import random
import re
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import course as C  # noqa: E402
import layout as L  # noqa: E402

WAFFLE = '/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_waffle'
ACTOR = '/usr/share/gazebo-11/media/models'
COLOUR = {'a': (0.10, 0.38, 0.90), 'b': (0.96, 0.62, 0.08)}
WALL_BODY, WALL_CAP = (0.80, 0.80, 0.78), (0.17, 0.19, 0.24)
KICK, POST, RAIL = (0.40, 0.44, 0.50), (0.20, 0.23, 0.28), (0.72, 0.56, 0.10)
GLASS = (0.62, 0.76, 0.84)
STEEL, DARK, PLATE = (0.62, 0.65, 0.69), (0.20, 0.23, 0.28), (0.74, 0.76, 0.78)
PRESS, PRESS_DARK, OIL = (0.16, 0.38, 0.42), (0.10, 0.25, 0.28), (0.55, 0.20, 0.14)
ARM, JOINT, WOOD = (0.90, 0.42, 0.10), (0.24, 0.26, 0.30), (0.62, 0.48, 0.32)
GREEN, RED, AMBER, WHITE, YELLOW = (0.10, 0.80, 0.32), (0.92, 0.12, 0.10), (1.0, 0.60, 0.05), (0.95, 0.95, 0.95), (0.95, 0.80, 0.12)
TRAY = 0.20                         # m above the floor
KICK_H = 0.36                       # m, the solid part of a guard
UNDER = 20.0                        # m under the floor, where what is not lit waits

# the press, on its own origin at the middle of its bed
PRESS_AT = (-2.36, 0.10)
SLIDE_TOP, STROKE = 1.34, 0.40      # m, the slide's middle at the top, and its way down
LINE_Y, LINE_Z, LINE_X, PITCH, BLANKS = 0.10, 0.715, -4.22, 0.62, 5      # the fourth blank lies under the die
# the arm: its shoulder, its two links, and the places it serves
ARM_AT, SHOULDER, UPPER, FORE, TOOL = (2.60, 0.0), 0.80, 0.85, 0.85, 0.34
PICK, PUT = (3.70, 1.00, 0.36), (1.45, 0.80, 0.70)

BEACONS = ((-0.98, -2.62), (0.98, 2.62), (0.98, -4.62))      # on the guards' corners and by the gate
COUNT = [0]


def col(rgb, a=1.0):
    return ' '.join(f'{c:.3f}' for c in rgb) + f' {a}'


def mat(rgb, emissive=0.0, alpha=1.0):
    e = f'<emissive>{col(tuple(c * emissive for c in rgb))}</emissive>' if emissive else ''
    return f'<material><ambient>{col(rgb, alpha)}</ambient><diffuse>{col(rgb, alpha)}</diffuse>{e}</material>'


def textured(name):
    return (f'<material><script><uri>model://cz_materials/materials/scripts</uri>'
            f'<uri>model://cz_materials/materials/textures</uri><name>CZ/{name}</name></script></material>')


def shape(geometry, pose, material, alpha=0.0):
    COUNT[0] += 1
    tr = f'<transparency>{alpha}</transparency>' if alpha else ''
    return (f'\n        <visual name="v{COUNT[0]}"><cast_shadows>false</cast_shadows><pose>{" ".join(f"{v:.4f}" for v in pose)}'
            f'</pose><geometry>{geometry}</geometry>{material}{tr}</visual>')


def box(sx, sy, sz, x=0.0, y=0.0, z=0.0, rgb=STEEL, yaw=0.0, e=0.0, pitch=0.0, alpha=0.0):
    return shape(f'<box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box>', (x, y, z, 0, pitch, yaw), mat(rgb, e), alpha)


def tube(r, ln, x=0.0, y=0.0, z=0.0, axis='z', rgb=STEEL, e=0.0):
    rot = {'z': (0, 0), 'x': (0, math.pi / 2), 'y': (math.pi / 2, 0)}[axis]
    return shape(f'<cylinder><radius>{r:.4f}</radius><length>{ln:.4f}</length></cylinder>', (x, y, z, *rot, 0), mat(rgb, e))


def ball(r, x=0.0, y=0.0, z=0.0, rgb=STEEL, e=0.0):
    return shape(f'<sphere><radius>{r:.4f}</radius></sphere>', (x, y, z, 0, 0, 0), mat(rgb, e))


def plate(sx, sy, pose, name):
    return shape(f'<plane><normal>0 0 1</normal><size>{sx:.4f} {sy:.4f}</size></plane>', pose, textured(name))


def solid_box(sx, sy, sz, z=None):
    COUNT[0] += 1
    return (f'\n        <collision name="c{COUNT[0]}"><pose>0 0 {sz / 2 if z is None else z:.4f} 0 0 0</pose>'
            f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>')


def static(name, x, y, inner, z=0.0, yaw=0.0):
    return (f'\n    <model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>'
            f'<link name="link">{inner}\n      </link></model>')


def moving(name, x, y, z, inner, yaw=0.0):
    """Kinematic, so that the hall's plugin can put it where it likes."""
    return (f'\n    <model name="{name}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose><link name="link">'
            f'<kinematic>true</kinematic><gravity>false</gravity><inertial><mass>1.0</mass></inertial>{inner}\n      </link></model>')


# ───────────────────────────────────────────────────────────────── the floor and the signs ──

FONT = ('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
        '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf')
# the zones' names on the floor: text, where, whether it runs along the y axis, and its size
STENCILS = (('AISLE 1', -2.10, -3.65, False, 50), ('AISLE 2', -L.AISLE_X, -0.75, True, 50), ('AISLE 3', -4.25, L.AISLE_Y, False, 50),
            ('AISLE 4', 2.10, L.AISLE_Y, False, 50), ('AISLE 5', L.AISLE_X, 0.75, True, 50), ('AISLE 6', 4.25, -3.65, False, 50),
            ('CROSS AISLE', 0.0, 1.45, True, 44), ('NORTH CROSSING', 0.0, 4.13, False, 23), ('SOUTH CROSSING', 0.0, -3.10, False, 23))


def textures(out):
    """The floor with its walkways, bays and stencils, the consoles and the signs."""
    from PIL import Image, ImageDraw, ImageFont
    d = os.path.join(out, 'models', 'cz_materials')
    tex, scripts = os.path.join(d, 'materials', 'textures'), os.path.join(d, 'materials', 'scripts')
    os.makedirs(tex, exist_ok=True)
    os.makedirs(scripts, exist_ok=True)
    path = next((f for f in FONT if os.path.exists(f)), None)

    def font(n):
        return ImageFont.truetype(path, n) if path else None
    s = 160                                             # pixels a metre
    w, h = int(2 * L.HALF_X * s), int(2 * L.HALF_Y * s)
    walk, line, inside = (126, 132, 140), (226, 196, 74), (84, 89, 96)
    img = Image.new('RGB', (w, h), walk)
    dr = ImageDraw.Draw(img)
    rng = random.Random(7)

    def px(x, y):
        return ((x + L.HALF_X) * s, (L.HALF_Y - y) * s)

    def rect(x0, y0, x1, y1, **k):
        a, b = px(x0, y1), px(x1, y0)
        dr.rectangle([*a, *b], **k)
    # poured concrete in bays of a metre and a half
    t = 1.5
    for i in range(int(2 * L.HALF_X / t) + 1):
        for j in range(int(2 * L.HALF_Y / t) + 1):
            v = rng.randint(-3, 3)
            dr.rectangle([i * t * s, j * t * s, (i + 1) * t * s, (j + 1) * t * s],
                         fill=tuple(c + v for c in walk), outline=tuple(c - 9 for c in walk), width=2)
    # the walkway's lines, 0.14 m from the guards and from the walls
    c0, c1, cy = L.CELL
    m = 0.14
    outer = [px(-L.HALF_X + 0.06 + m, L.HALF_Y - 0.06 - m), px(L.HALF_X - 0.06 - m, -L.HALF_Y + 0.06 + m)]
    dr.rectangle([*outer[0], *outer[1]], outline=line, width=9)
    rect(-L.GATE_W / 2, -L.HALF_Y, L.GATE_W / 2, -L.HALF_Y + 0.06 + m + 0.06, fill=walk)
    for q in (-1, 1):
        a, b = sorted((q * (c0 - m), q * (c1 + m)))
        rect(a, -cy - m, b, cy + m, outline=line, width=9)
        a, b = sorted((q * c0, q * c1))
        rect(a, -cy, b, cy, fill=inside)
        for k in range(8):                              # a grating inside the guards
            y = -cy + (k + 0.5) * 2 * cy / 8
            dr.line([px(a, y), px(b, y)], fill=tuple(c - 7 for c in inside), width=3)
    # the service bays, hatched
    bw, bd = L.BAY
    for k, (bx, by, (dx, dy)) in L.BAYS.items():
        x0, x1 = sorted((bx + dx * bd, bx)) if dx else (bx - bw / 2, bx + bw / 2)
        y0, y1 = sorted((by + dy * bd, by)) if dy else (by - bw / 2, by + bw / 2)
        a, b = px(x0, y1), px(x1, y0)
        tile = Image.new('RGB', (int(b[0] - a[0]), int(b[1] - a[1])), (70, 74, 80))
        q = ImageDraw.Draw(tile)
        for i in range(-tile.size[1], tile.size[0], 46):
            q.polygon([(i, tile.size[1]), (i + 20, tile.size[1]), (i + 20 + tile.size[1], 0), (i + tile.size[1], 0)], fill=(196, 170, 62))
        pad = 24
        q.rectangle([pad, pad, tile.size[0] - pad, tile.size[1] - pad], fill=walk)
        name = Image.new('L', (120, 40), 0)
        ImageDraw.Draw(name).text((60, 20), f'BAY {k}', font=font(28), fill=235, anchor='mm')
        if dx:
            name = name.rotate(90, expand=True)
        at = [int((u - v) / 2) for u, v in zip(tile.size, name.size)]
        tile.paste(Image.new('RGB', name.size, (236, 239, 243)), at, name)
        img.paste(tile, (int(a[0]), int(a[1])))
        # the walkway's line is broken before a bay
        if dy:
            rect(x0, by - dy * m - 0.05, x1, by - dy * m + 0.05, fill=walk)
        else:
            rect(bx - dx * m - 0.05, y0, bx - dx * m + 0.05, y1, fill=walk)
    # the fire doors' thresholds
    for x, y in L.DOOR_AT.values():
        rect(x - 0.05, y - (L.HALF_Y - cy) / 2, x + 0.05, y + (L.HALF_Y - cy) / 2, fill=(150, 44, 38))
    # the stations: a ring with its four ticks
    for x, y in L.STATION.values():
        cx, cyy = px(x, y)
        r = 0.20 * s
        dr.ellipse([cx - r, cyy - r, cx + r, cyy + r], outline=(236, 239, 243), width=6)
        for ax, ay in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            dr.line([cx + ax * (r - 10), cyy + ay * (r - 10), cx + ax * (r + 14), cyy + ay * (r + 14)], fill=(236, 239, 243), width=6)
    for text, x, y, along, n in STENCILS:
        f = font(n)
        l0, t0, r0, b0 = dr.textbbox((0, 0), text, font=f)
        im = Image.new('L', (int(r0 - l0) + 8, int(b0 - t0) + 8), 0)
        ImageDraw.Draw(im).text((4 - l0, 4 - t0), text, font=f, fill=235)
        if along:
            im = im.rotate(90, expand=True)
        cx, cyy = px(x, y)
        img.paste(Image.new('RGB', im.size, (236, 239, 243)), (int(cx - im.size[0] / 2), int(cyy - im.size[1] / 2)), im)
    img.save(os.path.join(tex, 'cz_floor.png'))
    names = ['floor']

    def sign(name, size, back, draw):
        im = Image.new('RGB', size, back)
        draw(ImageDraw.Draw(im), *size)
        im.save(os.path.join(tex, f'cz_{name}.png'))
        names.append(name)

    def apron(q, w, h):
        q.rectangle([8, 8, w - 8, h - 8], outline=(70, 150, 92), width=8)
        q.text((w / 2, h * 0.74), 'ASSEMBLY POINT', font=font(56), fill=(226, 236, 229), anchor='mm')
        for a, b in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
            x, y = w / 2 + a * 46, h * 0.36 + b * 46
            q.polygon([(x, y), (x + a * 44, y), (x + a * 22, y - 0), (x + a * 44, y + b * 44), (x, y + b * 44)], fill=(70, 150, 92))
        q.ellipse([w / 2 - 26, h * 0.36 - 26, w / 2 + 26, h * 0.36 + 26], fill=(226, 236, 229))
    sign('apron', (900, 420), (62, 68, 76), apron)

    def console(q, w, h):
        q.rectangle([10, 10, w - 10, h - 10], outline=(120, 130, 146), width=5)
        q.text((w / 2, 48), 'PRESS HALL', font=font(44), fill=(236, 239, 243), anchor='mm')
        q.rectangle([40, 90, w - 40, 180], fill=(16, 22, 32), outline=(84, 104, 132), width=4)
        q.text((w / 2, 135), 'START ON CLEARANCE', font=font(26), fill=(206, 216, 230), anchor='mm')
        for i, (c, t) in enumerate((((24, 148, 74), 'START'), ((176, 36, 34), 'STOP'))):
            x = w * (0.30 + 0.40 * i)
            q.ellipse([x - 44, 204, x + 44, 292], fill=c, outline=(214, 220, 228), width=6)
            q.text((x, 316), t, font=font(24), fill=(214, 220, 228), anchor='mm')
    sign('console', (440, 340), (30, 35, 44), console)

    def danger(q, w, h):
        q.rectangle([0, 0, w, 74], fill=(186, 40, 34))
        q.text((w / 2, 38), 'DANGER', font=font(52), fill=(255, 255, 255), anchor='mm')
        q.text((w / 2, 120), 'AUTOMATIC START', font=font(32), fill=(34, 38, 48), anchor='mm')
        q.text((w / 2, 164), 'KEEP CLEAR', font=font(32), fill=(34, 38, 48), anchor='mm')
    sign('danger', (400, 200), (244, 245, 246), danger)
    for k, text in (('w', 'FIRE DOOR WEST'), ('e', 'FIRE DOOR EAST')):
        def door(q, w, h, text=text):
            q.rectangle([12, 12, w - 12, h - 12], outline=(236, 239, 243), width=6)
            q.text((w / 2, h / 2 - 34), text, font=font(56), fill=(240, 242, 244), anchor='mm')
            q.text((w / 2, h / 2 + 40), 'KEEP SHUT', font=font(40), fill=(240, 242, 244), anchor='mm')
        sign(f'door_{k}', (780, 300), (150, 44, 38), door)
    mats = ''.join(f"""material CZ/{x}
{{
  technique
  {{
    pass
    {{
      ambient 0.95 0.95 0.95 1
      diffuse 1 1 1 1
      specular 0.05 0.05 0.05 1 5
      texture_unit
      {{
        texture cz_{x}.png
        filtering anisotropic
        max_anisotropy 8
      }}
    }}
  }}
}}

""" for x in names)
    open(os.path.join(scripts, 'cz.material'), 'w').write(mats)
    open(os.path.join(d, 'model.config'), 'w').write(
        '<?xml version="1.0"?><model><name>cz_materials</name><version>1.0</version>'
        '<sdf version="1.6">model.sdf</sdf><description>floor, console and signs</description></model>\n')
    open(os.path.join(d, 'model.sdf'), 'w').write(
        '<?xml version="1.0"?><sdf version="1.6"><model name="cz_materials"><static>true</static>'
        '<link name="l"/></model></sdf>\n')


# ────────────────────────────────────────────────────────────────────── walls and guards ──

def outline(s):
    """The guard round a cell, as the corners of its boundary with the bays let in; s is -1 west, 1 east."""
    c0, c1, cy = L.CELL
    w, d = L.BAY
    mine = [v for v in L.BAYS.values() if v[0] * s > 0]
    south = next(v for v in mine if v[1] == -cy)
    north = next(v for v in mine if v[1] == cy)
    end = next(v for v in mine if v[2][0])
    sx, nx = abs(south[0]), abs(north[0])
    pts = [(c0, -cy), (sx - w / 2, -cy), (sx - w / 2, -cy + d), (sx + w / 2, -cy + d), (sx + w / 2, -cy), (c1, -cy),
           (c1, end[1] - w / 2), (c1 - d, end[1] - w / 2), (c1 - d, end[1] + w / 2), (c1, end[1] + w / 2), (c1, cy),
           (nx + w / 2, cy), (nx + w / 2, cy - d), (nx - w / 2, cy - d), (nx - w / 2, cy), (c0, cy)]
    return [(s * x, y) for x, y in pts]


def guard(s):
    """Kick plate, glazing, posts and top rail along the outline, just inside it."""
    pts, out, th = outline(s), '', 0.04
    inset = []
    n = len(pts)
    for i in range(n):
        (x0, y0), (x1, y1), (x2, y2) = pts[i - 1], pts[i], pts[(i + 1) % n]
        turn = 1 if s > 0 else -1                       # the outline runs anticlockwise in the east
        vx, vy = 0.0, 0.0
        for (px, py), (qx, qy) in (((x0, y0), (x1, y1)), ((x1, y1), (x2, y2))):
            ln = math.hypot(qx - px, qy - py)
            vx += -turn * (qy - py) / ln
            vy += turn * (qx - px) / ln
        inset.append((x1 + vx * th / 2, y1 + vy * th / 2))
    for i in range(n):
        (x0, y0), (x1, y1) = inset[i], inset[(i + 1) % n]
        ln, yaw = math.hypot(x1 - x0, y1 - y0), math.atan2(y1 - y0, x1 - x0)
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        out += box(ln, th, KICK_H, cx, cy, KICK_H / 2, KICK, yaw)
        out += box(ln, 0.012, L.WALL_H - KICK_H - 0.06, cx, cy, (KICK_H + L.WALL_H - 0.06) / 2, GLASS, yaw, alpha=0.78)
        out += box(ln, th + 0.01, 0.05, cx, cy, L.WALL_H - 0.03, RAIL, yaw)
        for k in range(1, round(ln / 1.1)):
            u = k / round(ln / 1.1)
            out += box(0.035, 0.035, L.WALL_H - KICK_H, x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, (L.WALL_H + KICK_H) / 2, POST, yaw)
        out += box(0.06, 0.06, L.WALL_H + 0.01, x0, y0, (L.WALL_H + 0.01) / 2, POST)
    return out


def stop_box(x, y, yaw):
    """An emergency stop on the guard beside a bay."""
    dx, dy = math.cos(yaw), math.sin(yaw)
    return (box(0.05, 0.10, 0.10, x + 0.02 * dx, y + 0.02 * dy, 0.98, YELLOW, yaw)
            + shape('<cylinder><radius>0.032</radius><length>0.035</length></cylinder>',
                    (x + 0.06 * dx, y + 0.06 * dy, 0.98, 0, math.pi / 2, yaw), mat(RED, 0.5)))


def hall(doors):
    out = []
    for name, x, y, sx, sy in L.boxes(doors):
        body = solid_box(sx, sy, L.WALL_H)
        if name.startswith('cell') or name.startswith('door') or name == 'gate':
            if name.startswith('cell'):
                out.append(static(f'cz_{name}', x, y, body))
            continue
        if name.startswith('wall_s'):                   # glazed: the camera looks over it
            inner = body + box(sx, sy, KICK_H, z=KICK_H / 2, rgb=WALL_BODY) + box(sx, 0.012, L.WALL_H - KICK_H - 0.05, z=(L.WALL_H + KICK_H) / 2, rgb=GLASS, alpha=0.80)
            inner += box(sx, 0.07, 0.05, z=L.WALL_H - 0.025, rgb=WALL_CAP)
            n = round(sx / 1.26)
            inner += ''.join(box(0.05, 0.07, L.WALL_H - KICK_H, -sx / 2 + 0.025 + (sx - 0.05) * i / n, 0, (L.WALL_H + KICK_H) / 2, WALL_CAP) for i in range(n + 1))
        else:
            inner = body + box(sx, sy, L.WALL_H, z=L.WALL_H / 2, rgb=WALL_BODY) + box(sx + 0.004, sy + 0.004, 0.02, z=L.WALL_H + 0.005, rgb=WALL_CAP)
        out.append(static(f'cz_{name}', x, y, inner))
    for s, side in ((-1, 'w'), (1, 'e')):
        stops = ''
        for bx, by, (dx, dy) in L.BAYS.values():
            if bx * s > 0:
                off = L.BAY[0] / 2 + 0.16
                stops += stop_box(bx + (off if dy else 0), by + (off if dx else 0), math.atan2(-dy, -dx))
        out.append(static(f'cz_guard_{side}', 0, 0, guard(s) + stops
                          + plate(0.56, 0.28, (-4.75 if s < 0 else 3.72, -L.CELL[2] - 0.004, 0.80, math.pi / 2, 0, 0), 'danger')))
    # the gate slides behind the wall; its collision is the layout's box
    g = L.GATE_W
    leaf = (solid_box(g, L.WALL_T, L.WALL_H, z=L.WALL_H / 2) + box(g - 0.02, 0.05, KICK_H, z=KICK_H / 2 + 0.01, rgb=(0.74, 0.62, 0.18))
            + box(g - 0.02, 0.014, L.WALL_H - KICK_H - 0.05, z=(L.WALL_H + KICK_H) / 2, rgb=GLASS, alpha=0.72)
            + box(g, 0.06, 0.06, z=L.WALL_H - 0.03, rgb=(0.74, 0.62, 0.18))
            + ''.join(box(0.05, 0.06, L.WALL_H, x=a * (g / 2 - 0.03), z=L.WALL_H / 2, rgb=(0.74, 0.62, 0.18)) for a in (-1, 0, 1)))
    out.append(moving('cz_gate', *L.GATE, 0.0, leaf))
    out.append(static('cz_gate_rail', g, -L.HALF_Y - 0.15, box(2 * g + 0.1, 0.03, 0.02, z=0.01, rgb=STEEL)))
    # the fire doors, shut across the corridor or folded in two against the outer wall
    depth = L.HALF_Y - L.CELL[2]
    for k, (x, y) in L.DOOR_AT.items():
        s = -1 if x < 0 else 1
        north = 1 if y > 0 else -1
        frame = ''.join(box(0.12, 0.06, L.WALL_H + 0.06, 0, yy, (L.WALL_H + 0.06) / 2, WALL_CAP)
                        for yy in (-north * (depth / 2 - 0.03), north * (depth / 2 - 0.09)))
        rgb = (0.62, 0.18, 0.15)
        if doors:
            span = depth - L.WALL_T / 2
            inner = solid_box(0.08, span, L.WALL_H) + box(0.08, span, L.WALL_H - 0.02, z=L.WALL_H / 2, rgb=rgb)
            inner += box(0.10, span, 0.04, z=L.WALL_H + 0.01, rgb=WALL_CAP)
            inner += ''.join(plate(1.30, 0.50, (a * 0.043, 0, 0.62, math.pi / 2, 0, a * math.pi / 2), f'door_{k[0]}') for a in (-1, 1))
            out.append(static(f'cz_door_{k}', x, y, inner))
        else:
            half = (depth - L.WALL_T / 2) / 2
            fold = ''.join(box(half, 0.022, L.WALL_H - 0.04, s * half / 2, -north * 0.024 * i, L.WALL_H / 2, tuple(c * (1 - 0.15 * i) for c in rgb))
                           for i in range(2))
            out.append(static(f'cz_door_{k}', x + s * 0.05, north * (L.HALF_Y - L.WALL_T / 2 - 0.014), fold))
        if not doors:
            out.append(static(f'cz_frame_{k}', x, y, frame))
    return ''.join(out)


# ─────────────────────────────────────────────────────────────────────────── the machines ──

def press():
    """A four-column hydraulic press with its accumulators, its pump unit and the line that feeds it."""
    out = box(1.50, 1.10, 0.52, z=0.26, rgb=PRESS) + box(1.36, 0.96, 0.10, z=0.57, rgb=PRESS_DARK)
    out += box(0.86, 0.66, 0.07, z=0.655, rgb=STEEL)                                                    # the lower die
    out += ''.join(tube(0.065, 1.12, a * 0.62, b * 0.42, 1.12, rgb=PLATE) for a in (-1, 1) for b in (-1, 1))
    out += ''.join(tube(0.10, 0.06, a * 0.62, b * 0.42, z, rgb=DARK) for a in (-1, 1) for b in (-1, 1) for z in (0.65, 1.64, 2.05))
    out += box(1.54, 1.14, 0.36, z=1.84, rgb=PRESS) + box(1.55, 1.15, 0.05, z=1.70, rgb=RAIL)
    out += tube(0.26, 0.26, z=2.14, rgb=PRESS_DARK) + tube(0.30, 0.04, z=2.05, rgb=STEEL) + tube(0.14, 0.10, z=2.31, rgb=STEEL)
    # the accumulators and the pump unit, in the cell's north-east corner
    ax, ay = 1.10, 1.05
    out += box(0.90, 0.60, 0.46, ax - 0.10, ay + 0.30, 0.23, PRESS_DARK) + tube(0.15, 0.40, ax - 0.22, ay + 0.24, 0.62, 'x', OIL)
    out += tube(0.08, 0.12, ax + 0.06, ay + 0.24, 0.62, 'x', DARK) + box(0.16, 0.20, 0.22, ax + 0.20, ay + 0.24, 0.57, STEEL)
    for i in range(3):
        x = ax - 0.95 - 0.27 * i
        out += tube(0.10, 0.90, x, ay + 0.42, 0.62, rgb=OIL) + ball(0.10, x, ay + 0.42, 1.07, OIL) + tube(0.035, 0.10, x, ay + 0.42, 1.18, rgb=STEEL)
        out += tube(0.02, 0.62, x, ay + 0.12, 0.26, 'y', STEEL)
    out += box(0.86, 0.10, 0.10, ax - 1.22, ay + 0.42, 0.34, DARK)
    out += tube(0.030, 1.58, 0.10, 0.74, 1.30, rgb=DARK) + tube(0.030, 0.64, 0.10, 0.44, 2.055, 'y', DARK) + tube(0.030, 0.66, 0.10, 1.06, 0.52, 'y', DARK)
    out += box(0.34, 0.12, 0.60, 0.40, -0.62, 1.16, DARK) + box(0.26, 0.02, 0.22, 0.40, -0.69, 1.28, (0.10, 0.30, 0.44), e=0.6)
    return out


def feed():
    """The blanks' roller line, through the press from end to end of the cell, with a hood at either end."""
    out = ''
    x0, x1 = LINE_X - 0.17, LINE_X + PITCH * BLANKS + 0.17        # a blank enters and leaves under a hood
    px = PRESS_AT[0]
    for a, b in ((x0, px - 0.78), (px + 0.78, x1)):
        c, ln = (a + b) / 2, b - a
        out += ''.join(box(ln, 0.05, 0.12, c, LINE_Y + q * 0.30, LINE_Z - 0.09, (0.30, 0.42, 0.56)) for q in (-1, 1))
        out += ''.join(box(0.06, 0.06, LINE_Z - 0.14, x, LINE_Y + q * 0.30, (LINE_Z - 0.14) / 2, DARK) for q in (-1, 1) for x in (a + 0.08, b - 0.08))
        n = int(ln / 0.11)
        out += ''.join(tube(0.030, 0.54, a + (i + 0.5) * ln / n, LINE_Y, LINE_Z - 0.045, 'y', PLATE) for i in range(n))
    for x in (x0 + 0.17, x1 - 0.17):
        out += box(0.46, 0.72, 0.34, x, LINE_Y, LINE_Z + 0.10, (0.30, 0.42, 0.56)) + box(0.47, 0.73, 0.03, x, LINE_Y, LINE_Z + 0.27, RAIL)
    return out


def robot_cell():
    """The arm's column, the pallet with its parts, the fixture and the controller."""
    x, y = ARM_AT
    out = box(0.62, 0.62, 0.04, x, y, 0.02, DARK) + tube(0.21, 0.40, x, y, 0.22, rgb=JOINT) + tube(0.24, 0.06, x, y, 0.42, rgb=STEEL)
    px, py, _ = PICK
    out += ''.join(box(1.00, 0.12, 0.022, px, py + 0.17 * i, 0.129, WOOD) for i in range(-2, 3))
    out += ''.join(box(0.10, 0.80, 0.10, px + 0.45 * i, py, 0.07, tuple(0.8 * c for c in WOOD)) for i in (-1, 0, 1))
    out += box(0.30, 0.30, 0.13, px, py, 0.205, (0.34, 0.37, 0.42))
    out += ''.join(box(0.24, 0.20, 0.16, px + a, py + b, 0.22, (0.56, 0.58, 0.62)) + tube(0.06, 0.03, px + a, py + b, 0.31, rgb=DARK)
                   for a, b in ((-0.34, -0.24), (-0.34, 0.24), (0.34, -0.24), (0.34, 0.24)))
    qx, qy, qz = PUT
    out += box(0.72, 0.62, qz - 0.16, qx, qy, (qz - 0.16) / 2, (0.44, 0.48, 0.54)) + box(0.78, 0.68, 0.05, qx, qy, qz - 0.135, STEEL)
    out += ''.join(box(0.05, 0.20, 0.13, qx + a * 0.24, qy, qz - 0.045, OIL) for a in (-1, 1))
    # the controller and a rack of finished parts on the south side
    out += box(0.60, 0.42, 0.92, 1.30, -1.62, 0.46, (0.80, 0.81, 0.82)) + box(0.61, 0.43, 0.05, 1.30, -1.62, 0.94, DARK)
    out += box(0.36, 0.02, 0.22, 1.30, -1.84, 0.70, (0.10, 0.30, 0.44), e=0.6) + ball(0.03, 1.10, -1.84, 0.50, GREEN, 0.5)
    for z in (0.10, 0.50, 0.90):
        out += box(1.10, 0.44, 0.03, 3.78, -1.70, z, STEEL)
        if z < 0.8:
            out += ''.join(box(0.24, 0.20, 0.16, 3.42 + 0.36 * i, -1.70, z + 0.10, (0.56, 0.58, 0.62)) for i in range(3))
    out += ''.join(box(0.04, 0.04, 0.94, 3.78 + a * 0.53, -1.70 + b * 0.20, 0.47, DARK) for a in (-1, 1) for b in (-1, 1))
    return out


def machines():
    px, py = PRESS_AT
    out = [static('cz_press', px, py, press()), static('cz_feed', 0, 0, feed()), static('cz_robot_cell', 0, 0, robot_cell())]
    out.append(moving('cz_slide', px, py, SLIDE_TOP, box(1.10, 0.76, 0.18, rgb=(0.22, 0.50, 0.55)) + box(0.78, 0.58, 0.08, z=-0.13, rgb=STEEL)
                      + tube(0.12, 0.62, z=0.38, rgb=PLATE) + ''.join(tube(0.095, 0.20, a * 0.62, b * 0.42, 0, rgb=(0.22, 0.50, 0.55)) for a in (-1, 1) for b in (-1, 1))
                      + box(1.12, 0.78, 0.03, z=-0.05, rgb=RAIL)))
    for i in range(BLANKS):
        out.append(moving(f'cz_blank_{i}', LINE_X + PITCH * i, LINE_Y, LINE_Z, box(0.42, 0.44, 0.022, rgb=(0.66, 0.68, 0.71))))
    x, y = ARM_AT
    out.append(moving('cz_arm_turret', x, y, SHOULDER, tube(0.19, 0.30, z=-0.20, rgb=ARM) + box(0.30, 0.34, 0.26, z=0.0, rgb=ARM)
                      + tube(0.13, 0.42, axis='y', rgb=JOINT)))
    out.append(moving('cz_arm_upper', x, y, SHOULDER, box(UPPER, 0.15, 0.17, UPPER / 2, rgb=ARM) + tube(0.115, 0.30, UPPER, axis='y', rgb=JOINT)
                      + box(UPPER * 0.6, 0.17, 0.05, UPPER / 2, rgb=JOINT)))
    out.append(moving('cz_arm_fore', x, y, SHOULDER, box(FORE, 0.12, 0.13, FORE / 2, rgb=ARM) + box(0.26, 0.20, 0.20, 0.02, rgb=ARM)
                      + tube(0.080, 0.20, FORE, axis='y', rgb=JOINT)))
    out.append(moving('cz_arm_tool', x, y, SHOULDER, tube(0.055, 0.20, z=-0.10, rgb=JOINT) + box(0.10, 0.30, 0.05, z=-0.21, rgb=STEEL)
                      + ''.join(box(0.05, 0.022, 0.14, y=a * 0.115, z=-0.29, rgb=DARK) for a in (-1, 1))))
    out.append(moving('cz_part', *PICK, box(0.24, 0.20, 0.16, rgb=(0.70, 0.74, 0.80)) + tube(0.06, 0.03, z=0.09, rgb=DARK)))
    return ''.join(out)


def beacons():
    """Three columns of three lamps, unlit; the lit ones wait under the floor until the plugin raises them."""
    out, order = '', (('green', GREEN, 0.10), ('amber', AMBER, 0.23), ('red', RED, 0.36))
    for i, (x, y) in enumerate(BEACONS):
        base = L.WALL_H if i < 2 else L.WALL_H - 0.10
        inner = tube(0.025, base + 0.02, z=(base + 0.02) / 2, rgb=DARK) if i == 2 else ''
        inner += tube(0.055, 0.03, z=base + 0.015, rgb=DARK) + tube(0.06, 0.02, z=base + 0.44, rgb=DARK)
        inner += ''.join(tube(0.058, 0.115, z=base + dz, rgb=tuple(0.30 * c + 0.05 for c in rgb)) for _, rgb, dz in order)
        out += static(f'cz_beacon_{i}', x, y, inner)
    for name, rgb, dz in order:
        inner = ''.join(tube(0.070, 0.12, x, y, (L.WALL_H if i < 2 else L.WALL_H - 0.10) + dz, rgb=rgb, e=1.0) for i, (x, y) in enumerate(BEACONS))
        out += moving(f'cz_lamp_{name}', 0, 0, -UNDER, inner)
    return out


def console():
    """The hall's control desk, outside, west of the gate."""
    x, y = -1.30, -4.86
    return static('cz_console', x, y, box(0.62, 0.30, 0.78, z=0.39, rgb=DARK) + box(0.66, 0.36, 0.04, y=-0.02, z=0.80, rgb=STEEL)
                  + box(0.60, 0.06, 0.48, y=0.10, z=1.06, rgb=DARK) + plate(0.56, 0.43, (0, 0.068, 1.06, math.pi / 2, 0, 0), 'console'))


def clothes(out):
    """Gazebo's actor, walking and standing, its sweater turned into a high-visibility jacket."""
    d = os.path.join(out, 'models', 'cz_technician')
    os.makedirs(os.path.join(d, 'meshes'), exist_ok=True)
    for name in ('walk', 'stand'):
        text = open(os.path.join(ACTOR, f'{name}.dae')).read()
        for effect, sid, rgb in (('sweater-green-effect', 'emission', '0.07 0.10 0.0 1'), ('sweater-green-effect', 'ambient', '0.55 0.80 0.06 1'),
                                 ('sweater-green-effect', 'diffuse', '0.55 0.80 0.06 1'), ('jeans-blue-effect', 'ambient', '0.09 0.12 0.24 1'),
                                 ('jeans-blue-effect', 'diffuse', '0.09 0.12 0.24 1')):
            text, n = re.subn(rf'(<effect id="{effect}">.*?<color sid="{sid}">)[^<]+(</color>)', rf'\g<1>{rgb}\g<2>', text, count=1, flags=re.S)
            assert n == 1, (name, effect, sid)
        open(os.path.join(d, 'meshes', f'cz_{name}.dae'), 'w').write(text)
    open(os.path.join(d, 'model.config'), 'w').write(
        '<?xml version="1.0"?><model><name>cz_technician</name><version>1.0</version>'
        '<sdf version="1.6">model.sdf</sdf><description>the technician, from Gazebo\'s media</description></model>\n')
    open(os.path.join(d, 'model.sdf'), 'w').write(
        '<?xml version="1.0"?><sdf version="1.6"><model name="cz_technician"><static>true</static>'
        '<link name="l"/></model></sdf>\n')


def technician(place):
    x, y, yaw = place or (0.0, 0.0, 0.0)
    z = 0.0 if place else -UNDER
    # the plugin keeps the helmet on the actor's head and the boots on its feet
    worn = moving('technician_helmet', x, y, z - UNDER, ball(0.120, 0.0, 0, 0.0, (0.84, 0.85, 0.87)) + tube(0.140, 0.014, 0.030, 0, 0.0, rgb=(0.84, 0.85, 0.87)))
    worn += ''.join(moving(f'technician_boot_{k}', x, y, z - UNDER, box(0.28, 0.105, 0.095, 0.055, 0, -0.012, (0.10, 0.09, 0.09))
                           + tube(0.056, 0.11, -0.015, 0, 0.065, rgb=(0.10, 0.09, 0.09))) for k in 'lr')
    legs = ''.join(f'\n        <collision name="leg_{k}"><pose>0 {q * 0.10} 0.40 0 0 0</pose><geometry><cylinder><radius>0.07</radius>'
                   f'<length>0.80</length></cylinder></geometry></collision>' for k, q in (('l', 1), ('r', -1)))
    return f"""
    <actor name="technician">
      <pose>{x:.4f} {y:.4f} {1.0 + z:.4f} 1.5707 0 {yaw + math.pi / 2:.4f}</pose>
      <skin><filename>model://cz_technician/meshes/cz_walk.dae</filename><scale>1.0</scale></skin>
      <animation name="walking"><filename>model://cz_technician/meshes/cz_walk.dae</filename><scale>1.0</scale><interpolate_x>true</interpolate_x></animation>
      <animation name="standing"><filename>model://cz_technician/meshes/cz_stand.dae</filename><scale>1.0</scale></animation>
    </actor>""" + moving('technician_legs', x, y, z, legs, yaw) + worn


def flat(name, x, y, sx, sy, z, material):
    return static(name, x, y, shape(f'<plane><normal>0 0 1</normal><size>{sx} {sy}</size></plane>', (0, 0, 0, 0, 0, 0), material), z=z)


def world_sdf(poses, place, doors, rate):
    parts = [flat('cz_floor', 0, 0, 2 * L.HALF_X, 2 * L.HALF_Y, 0.002, textured('floor')),
             flat('cz_apron', 0, -L.HALF_Y - 1.36, 5.0, 2.33, 0.001, textured('apron')),
             hall(doors), machines(), beacons(), console(), technician(place)]
    inc = ''.join(f"""
    <include><uri>model://cz_{r}</uri><name>{r}</name><pose>{x:.4f} {y:.4f} 0.01 0 0 {yaw:.4f}</pose></include>"""
                  for r, (x, y, yaw) in poses.items())
    tx, ty, tyaw = place or (0.0, 0.0, 0.0)
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="hall">
    <gravity>0 0 -9.8</gravity>
    <physics type="ode"><max_step_size>0.002</max_step_size><real_time_factor>{rate}</real_time_factor>
      <real_time_update_rate>{500 * rate:.0f}</real_time_update_rate></physics>
    <scene><ambient>0.60 0.60 0.63 1</ambient><background>0.07 0.08 0.11 1</background>
      <shadows>false</shadows><grid>false</grid><origin_visual>false</origin_visual></scene>
    <light name="sun" type="directional"><cast_shadows>false</cast_shadows><pose>0 0 15 0 0 0</pose>
      <diffuse>0.82 0.82 0.80 1</diffuse><specular>0.05 0.05 0.05 1</specular>
      <direction>-0.25 0.35 -1</direction></light>
    <model name="ground_plane"><static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision>
        <visual name="v"><cast_shadows>false</cast_shadows><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>{mat((0.12, 0.13, 0.17))}</visual>
      </link>
    </model>{''.join(parts)}{inc}
    <plugin name="hall" filename="libhall_plugin.so">
      <present>{'true' if place else 'false'}</present><technician>{tx:.4f} {ty:.4f} {tyaw:.4f}</technician>
      <slide>{PRESS_AT[0]} {PRESS_AT[1]} {SLIDE_TOP}</slide><stroke>{STROKE}</stroke>
      <line>{LINE_Y} {LINE_Z} {LINE_X}</line><pitch>{PITCH}</pitch><blanks>{BLANKS}</blanks>
      <arm>{ARM_AT[0]} {ARM_AT[1]} {SHOULDER}</arm><upper>{UPPER}</upper><fore>{FORE}</fore><tool>{TOOL}</tool>
      <pick>{PICK[0]} {PICK[1]} {PICK[2]}</pick><put>{PUT[0]} {PUT[1]} {PUT[2]}</put>
      <gate>{L.GATE_W}</gate>
    </plugin>
  </world>
</sdf>
"""


def robot_model(out, r, noise):
    dst = os.path.join(out, 'models', f'cz_{r}')
    if os.path.exists(dst):
        shutil.rmtree(dst)
    shutil.copytree(WAFFLE, dst)
    p = os.path.join(dst, 'model.sdf')
    sdf = open(p).read()
    sdf = re.sub(r'<sensor name="camera" type="camera">.*?</sensor>', '', sdf, flags=re.S)
    sdf = re.sub(r'(<sensor name="hls_lfcd_lds".*?<samples>)\d+(</samples>)', r'\g<1>720\g<2>', sdf, flags=re.S)
    sdf = re.sub(r'(<sensor name="hls_lfcd_lds".*?<range>.*?<max>)[^<]+(</max>)', r'\g<1>10.0\g<2>', sdf, flags=re.S)
    sdf = re.sub(r'(<sensor name="hls_lfcd_lds".*?<noise>.*?<stddev>)[^<]+(</stddev>)', rf'\g<1>{noise}\g<2>',
                 sdf, flags=re.S)
    sdf = sdf.replace('<visualize>true</visualize>', '<visualize>false</visualize>')
    c = COLOUR[r]
    tray = f"""
      <visual name="tray"><cast_shadows>false</cast_shadows><pose>-0.064 0 {TRAY - 0.018:.3f} 0 0 0</pose>
        <geometry><box><size>0.34 0.34 0.025</size></box></geometry>{mat(c, 0.35)}</visual>
      <visual name="tray_nose"><cast_shadows>false</cast_shadows><pose>0.085 0 {TRAY - 0.003:.3f} 0 0 0</pose>
        <geometry><box><size>0.035 0.20 0.012</size></box></geometry>{mat(WHITE)}</visual>"""
    sdf = sdf.replace('<link name="base_link">', '<link name="base_link">' + tray, 1)
    sdf = re.sub(r'<model name=["\']turtlebot3_waffle["\']>', f'<model name="cz_{r}">', sdf)
    sdf = sdf.replace('<!-- <namespace>/tb3</namespace> -->', f'<namespace>/{r}</namespace>')
    sdf = sdf.replace('<frame_name>base_scan</frame_name>', f'<frame_name>{r}/base_scan</frame_name>')
    sdf = sdf.replace('<odometry_frame>odom</odometry_frame>', f'<odometry_frame>{r}/odom</odometry_frame>')
    sdf = sdf.replace('<robot_base_frame>base_footprint</robot_base_frame>',
                      f'<robot_base_frame>{r}/base_footprint</robot_base_frame>')
    sdf = sdf.replace('<frame_name>imu_link</frame_name>', f'<frame_name>{r}/imu_link</frame_name>')
    open(p, 'w').write(sdf)
    cfg = os.path.join(dst, 'model.config')
    text = open(cfg).read()
    open(cfg, 'w').write(re.sub(r'<name>[^<]*</name>', f'<name>cz_{r}</name>', text, count=1))
    for must in ('<max>10.0</max>', '<samples>720</samples>', f'<namespace>/{r}</namespace>', f'{r}/odom',
                 f'{r}/base_scan', '<visual name="tray">'):
        assert must in sdf, f'{r}: {must} not set'
    assert 'type="camera"' not in sdf


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--formulation', required=True, choices=C.FORMULATIONS)
    ap.add_argument('--behaviour', required=True, choices=('still', 'walk', 'evader', 'gone'))
    ap.add_argument('--technician', help='"x,y": where the technician stands, in place of tools/technician.py\'s')
    ap.add_argument('--out', required=True)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--noise', type=float, default=0.01)
    ap.add_argument('--rate', type=float, default=1.0)
    a = ap.parse_args()
    f = a.formulation
    if a.behaviour == 'gone':
        where = None
    elif a.technician:
        where = tuple(float(v) for v in a.technician.split(','))
    else:
        import technician as T
        where = T.start(f, a.behaviour, a.seed)
    rng = random.Random(f'{f}-{a.seed}')
    poses = {}
    for r in C.TEAM[f]:
        x, y = C.dock(f, r)
        poses[r] = (x + rng.uniform(-0.03, 0.03), y + rng.uniform(-0.03, 0.03),
                    L.wrap(math.pi / 2 + rng.uniform(-math.radians(3), math.radians(3))))
    os.makedirs(a.out, exist_ok=True)
    textures(a.out)
    clothes(a.out)
    for r in poses:
        robot_model(a.out, r, a.noise)
    place = (*where, rng.uniform(-math.pi, math.pi)) if where else None
    open(os.path.join(a.out, 'world.sdf'), 'w').write(world_sdf(poses, place, C.doors(f), a.rate))
    json.dump({'formulation': f, 'behaviour': a.behaviour, 'seed': a.seed, 'rate': a.rate, 'noise': a.noise,
               'doors': C.doors(f), 'poses': {r: [round(v, 4) for v in p] for r, p in poses.items()},
               'technician': [round(float(v), 4) for v in where] if where else None},
              open(os.path.join(a.out, 'world.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
