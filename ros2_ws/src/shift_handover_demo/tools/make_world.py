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
The world of one run of the shift handover.

    make_world.py --state a|c|none --formulation F --out DIR [--office] [--loss L] [--seed 0]
                  [--noise 0.01] [--rate 1.0]

--state is the pump whose relief valve is off, --office puts the safety office into the
night robot's round, --loss is what the link loses. Writes DIR/world.sdf, DIR/models/ and
DIR/world.json. The hall is tools/layout.py's: three pump sets on plinths, each with its
start panel to the south and its relief valve to the north, over a service alley; the
bench, the control desk and the rack of suspended permits. The robots are TurtleBot3
Waffles without their cameras, with a 10 m laser of 720 rays and a tray of their colour,
blue for d and amber for n. The seed perturbs their poses by up to 0.03 m and 3 degrees.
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
import layout as L  # noqa: E402
import steps as T  # noqa: E402

WAFFLE = '/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_waffle'
COLOUR = {'d': (0.10, 0.38, 0.90), 'n': (0.96, 0.62, 0.08)}
WALL_BODY, WALL_CAP, DOOR_LEAF = (0.80, 0.80, 0.78), (0.17, 0.19, 0.24), (0.36, 0.39, 0.44)
CONCRETE, STEEL, DARK = (0.56, 0.57, 0.58), (0.62, 0.65, 0.69), (0.22, 0.25, 0.30)
CASING, MOTOR, PIPE = (0.20, 0.42, 0.46), (0.33, 0.38, 0.46), (0.70, 0.72, 0.74)
BRASS, YELLOW = (0.80, 0.36, 0.12), (0.93, 0.76, 0.20)
GREEN, RED, WHITE = (0.10, 0.80, 0.32), (0.92, 0.12, 0.10), (0.95, 0.95, 0.95)
TRAY = 0.20                         # m above the floor
PUFFS = 60
SHAFT_Z = 0.62                      # m, the pumps' axis
LINE = (2.36, 0.52)                 # y of the relief line, z of its flange


def col(rgb, a=1.0):
    return ' '.join(f'{c:.3f}' for c in rgb) + f' {a}'


def mat(rgb, emissive=0.0, alpha=1.0):
    e = f'<emissive>{col(tuple(c * emissive for c in rgb))}</emissive>' if emissive else ''
    return f'<material><ambient>{col(rgb, alpha)}</ambient><diffuse>{col(rgb, alpha)}</diffuse>{e}</material>'


def textured(name):
    return (f'<material><script><uri>model://sh_materials/materials/scripts</uri>'
            f'<uri>model://sh_materials/materials/textures</uri><name>SH/{name}</name></script></material>')


COUNT = [0]


def shape(geometry, pose, material, alpha=0.0):
    COUNT[0] += 1
    tr = f'<transparency>{alpha}</transparency>' if alpha else ''
    return (f'\n        <visual name="v{COUNT[0]}"><cast_shadows>false</cast_shadows><pose>{" ".join(f"{v:.4f}" for v in pose)}'
            f'</pose><geometry>{geometry}</geometry>{material}{tr}</visual>')


def box(sx, sy, sz, x=0.0, y=0.0, z=0.0, rgb=STEEL, yaw=0.0, e=0.0):
    return shape(f'<box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box>', (x, y, z, 0, 0, yaw), mat(rgb, e))


def tube(r, ln, x=0.0, y=0.0, z=0.0, axis='z', rgb=STEEL, e=0.0):
    rot = {'z': (0, 0), 'x': (0, math.pi / 2), 'y': (math.pi / 2, 0)}[axis]
    return shape(f'<cylinder><radius>{r:.4f}</radius><length>{ln:.4f}</length></cylinder>', (x, y, z, *rot, 0), mat(rgb, e))


def plate(sx, sy, pose, name):
    return shape(f'<plane><normal>0 0 1</normal><size>{sx:.4f} {sy:.4f}</size></plane>', pose, textured(name))


def solid_box(sx, sy, sz):
    COUNT[0] += 1
    return (f'\n        <collision name="c{COUNT[0]}"><pose>0 0 {sz / 2:.4f} 0 0 0</pose>'
            f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>')


def static(name, x, y, inner, z=0.0, yaw=0.0):
    return (f'\n    <model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>'
            f'<link name="link">{inner}\n      </link></model>')


def moving(name, x, y, z, inner, yaw=0.0):
    """Kinematic, so that the plant plugin can put it where it likes."""
    return (f'\n    <model name="{name}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose><link name="link">'
            f'<kinematic>true</kinematic><gravity>false</gravity><inertial><mass>1.0</mass></inertial>{inner}\n      </link></model>')


def valve(lift=0.0):
    """A spring-loaded relief valve: base flange, body, bonnet and cap, on its own origin."""
    return (tube(0.105, 0.03, z=lift + 0.015, rgb=STEEL) + tube(0.075, 0.15, z=lift + 0.10, rgb=BRASS, e=0.25)
            + tube(0.055, 0.12, y=0.07, z=lift + 0.11, axis='y', rgb=BRASS, e=0.25)
            + tube(0.09, 0.02, z=lift + 0.18, rgb=STEEL) + tube(0.05, 0.13, z=lift + 0.25, rgb=BRASS, e=0.25)
            + tube(0.03, 0.05, z=lift + 0.33, rgb=DARK))


def pump(k, off):
    """The set on its own origin, the pump's centre: plinth, base plate, motor, casing, pipes, panel."""
    px, py = L.PLINTH
    out = solid_box(px, py, 0.30)
    out += box(px, py, 0.30, z=0.15, rgb=CONCRETE) + box(px - 0.16, 0.56, 0.05, z=0.325, rgb=DARK)
    out += box(px + 0.004, 0.03, 0.04, y=-py / 2 + 0.013, z=0.285, rgb=YELLOW) + box(px + 0.004, 0.03, 0.04, y=py / 2 - 0.013, z=0.285, rgb=YELLOW)
    z = SHAFT_Z
    # the motor, with its fins, its terminal box and its feet
    out += tube(0.20, 0.56, x=0.44, z=z, axis='x', rgb=MOTOR) + tube(0.17, 0.10, x=0.76, z=z, axis='x', rgb=DARK)
    out += ''.join(tube(0.212, 0.012, x=0.22 + 0.07 * i, z=z, axis='x', rgb=(0.27, 0.31, 0.38)) for i in range(7))
    out += box(0.16, 0.12, 0.10, x=0.44, z=z + 0.24, rgb=DARK) + box(0.44, 0.34, 0.09, x=0.44, z=0.39, rgb=DARK)
    # the casing, its suction and its discharge
    out += tube(0.27, 0.20, x=-0.36, z=z, axis='x', rgb=CASING) + tube(0.13, 0.26, x=-0.54, z=z, axis='x', rgb=CASING)
    out += tube(0.19, 0.03, x=-0.68, z=z, axis='x', rgb=STEEL) + tube(0.11, 0.20, x=-0.76, z=z, axis='x', rgb=PIPE)
    out += box(0.24, 0.30, 0.09, x=-0.36, z=0.39, rgb=DARK)
    out += tube(0.09, 0.62, x=-0.36, z=z + 0.50, rgb=PIPE) + tube(0.15, 0.03, x=-0.36, z=z + 0.30, rgb=STEEL)
    # the relief line leaves the discharge to the north and goes down to its flange
    y, zf = LINE
    out += tube(0.045, y - 1.7 + 0.36, x=-0.18, y=(y - 1.7 - 0.36) / 2 + 0.18, z=1.02, axis='y', rgb=PIPE)
    # the start panel, on the south face
    out += box(0.44, 0.10, 0.36, y=-py / 2 - 0.02, z=0.72, rgb=DARK) + box(0.06, 0.08, 0.46, y=-py / 2 - 0.02, z=0.32, rgb=DARK)
    out += plate(0.40, 0.32, (0, -py / 2 - 0.0725, 0.72, math.pi / 2, 0, 0), f'panel_{k}')
    return static(f'pump_{k}', *L.PUMPS[k], out) + relief(k, off) + moving(
        f'rotor_{k}', L.PUMPS[k][0] + 0.02, L.PUMPS[k][1], z,
        tube(0.10, 0.20, axis='x', rgb=STEEL) + tube(0.14, 0.03, x=-0.07, axis='x', rgb=YELLOW)
        + tube(0.14, 0.03, x=0.07, axis='x', rgb=YELLOW)
        + ''.join(box(0.13, 0.035, 0.035, y=0.125 * math.cos(a), z=0.125 * math.sin(a), rgb=c, e=0.4)
                  for a, c in ((0, RED), (math.pi / 2, WHITE), (math.pi, RED), (1.5 * math.pi, WHITE))))


def relief(k, off):
    """The end of the relief line behind the pump, with its valve, or open."""
    x, y = L.PUMPS[k][0], L.VALVE_Y
    stand = tube(0.045, 0.16, z=0.86, rgb=PIPE)
    if k == off:
        # the line ends over the alley at 0.78 m, above the laser's plane; the plugin's release starts here
        lone = static(f'blank_{k}', x, y, tube(0.105, 0.03, z=0.0, rgb=STEEL) + tube(0.052, 0.034, z=-0.002, rgb=(0.03, 0.03, 0.03)), z=0.78)
        return static(f'line_{k}', x, y, stand + relief_arm()) + lone
    s = L.VALVE
    body = solid_box(s, s, 0.44) + box(s, s, 0.38, z=0.19, rgb=DARK) + valve(0.38)
    return static(f'valve_{k}', x, y, body + stand + relief_arm())


def relief_arm():
    """From the pump's own line to the riser over the valve."""
    y0 = LINE[0]
    return tube(0.045, L.VALVE_Y - y0 + 0.10, x=0.0, y=(y0 - L.VALVE_Y) / 2, z=0.94, axis='y', rgb=PIPE) \
        + tube(0.045, 0.20, x=-0.09, y=y0 - L.VALVE_Y - 0.02, z=0.98, axis='x', rgb=PIPE)


def lamp(name, x, y, z, rgb, r=0.055):
    return moving(name, x, y, z - 20.0, shape(f'<sphere><radius>{r}</radius></sphere>', (0, 0, 0, 0, 0, 0), mat(rgb, 1.0)))


FONT = ('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
        '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf')


def textures(out):
    """The floor with its walkways and stencils, the panels, the rack's cards and the desk's screen."""
    from PIL import Image, ImageDraw, ImageFont
    d = os.path.join(out, 'models', 'sh_materials')
    tex, scripts = os.path.join(d, 'materials', 'textures'), os.path.join(d, 'materials', 'scripts')
    os.makedirs(tex, exist_ok=True)
    os.makedirs(scripts, exist_ok=True)
    path = next((f for f in FONT if os.path.exists(f)), None)

    def font(n):
        return ImageFont.truetype(path, n) if path else None
    s = 160                                             # pixels a metre
    w, h = int(2 * L.HALF_X * s), int(2 * L.HALF_Y * s)
    img = Image.new('RGB', (w, h), (104, 110, 118))
    dr = ImageDraw.Draw(img)
    rng = random.Random(7)

    def px(x, y):
        return ((x + L.HALF_X) * s, (L.HALF_Y - y) * s)
    t = 0.8
    for i in range(int(2 * L.HALF_X / t) + 1):
        for j in range(int(2 * L.HALF_Y / t) + 1):
            v = rng.randint(-3, 3)
            dr.rectangle([i * t * s, j * t * s, (i + 1) * t * s, (j + 1) * t * s],
                         fill=(104 + v, 110 + v, 118 + v), outline=(94, 100, 108), width=2)

    def rect(x0, y0, x1, y1, **k):
        a, b = px(x0, y1), px(x1, y0)
        dr.rectangle([*a, *b], **k)
    # the walkways, between two lines
    walk, line = (120, 127, 136), (214, 190, 92)
    rect(-8, -0.9, 8, 0.45, fill=walk)
    rect(-8, 3.0, 8, 3.95, fill=walk)
    for x in (-5.2, 5.2):
        rect(x - 0.45, 0.45, x + 0.45, 3.0, fill=walk)
    for y in (-0.9, 3.95):
        dr.line([px(-8, y), px(8, y)], fill=line, width=9)
    for x0, x1 in ((-8, -5.65), (-4.75, 4.75), (5.65, 8)):
        dr.line([px(x0, 0.45), px(x1, 0.45)], fill=line, width=9)
        dr.line([px(x0, 3.0), px(x1, 3.0)], fill=line, width=9)
    for x in (-5.65, -4.75, 4.75, 5.65):
        dr.line([px(x, 0.45), px(x, 3.0)], fill=line, width=9)
    # the pump sets' bays, hatched
    for k, (x, y) in L.PUMPS.items():
        rect(x - 1.05, 0.72, x + 1.05, 2.86, fill=(86, 92, 100), outline=(150, 156, 164), width=5)
        dr.text(px(x - 0.62, 0.90), k.upper(), font=font(58), fill=(232, 235, 238), anchor='mm')
    for text, x, y, n in (('SERVICE ALLEY', 0, 3.47, 44), ('CONTROL ROOM', 6.3, -2.62, 44), ('SAFETY OFFICE', -6.3, -2.62, 44),
                          ('WORKSHOP', -6.6, 3.20, 40), ('PUMP HALL', 0, -0.60, 44)):
        dr.text(px(x, y), text, font=font(n), fill=(196, 202, 208), anchor='mm')
    img.save(os.path.join(tex, 'sh_floor.png'))
    names = ['floor']
    for k in L.PUMPS:
        im = Image.new('RGB', (400, 320), (30, 35, 44))
        q = ImageDraw.Draw(im)
        q.rectangle([10, 10, 390, 310], outline=(120, 130, 146), width=5)
        q.text((200, 74), f'PUMP {k.upper()}', font=font(62), fill=(236, 239, 243), anchor='mm')
        q.text((200, 134), 'DUTY' if k == 'b' else 'STANDBY', font=font(34), fill=(160, 170, 186), anchor='mm')
        q.ellipse([66, 188, 156, 278], fill=(24, 148, 74), outline=(214, 220, 228), width=6)
        q.ellipse([244, 188, 334, 278], fill=(176, 36, 34), outline=(214, 220, 228), width=6)
        q.text((111, 234), 'I', font=font(52), fill=(240, 244, 248), anchor='mm')
        q.text((289, 234), 'O', font=font(52), fill=(240, 244, 248), anchor='mm')
        im.save(os.path.join(tex, f'sh_panel_{k}.png'))
        names.append(f'panel_{k}')
    for k in ('a', 'c', 'none'):
        im = Image.new('RGB', (300, 420), (247, 240, 206) if k != 'none' else (236, 239, 242))
        q = ImageDraw.Draw(im)
        q.rectangle([0, 0, 300, 74], fill=(186, 40, 34) if k != 'none' else (84, 96, 112))
        q.text((150, 38), 'SUSPENDED' if k != 'none' else 'PERMITS', font=font(38), fill=(255, 255, 255), anchor='mm')
        if k != 'none':
            q.text((150, 176), k.upper(), font=font(150), fill=(34, 38, 48), anchor='mm')
            q.text((150, 290), 'RELIEF VALVE', font=font(32), fill=(34, 38, 48), anchor='mm')
            q.text((150, 336), 'REMOVED', font=font(38), fill=(186, 40, 34), anchor='mm')
        else:
            q.text((150, 220), 'NONE', font=font(70), fill=(84, 96, 112), anchor='mm')
        im.save(os.path.join(tex, f'sh_card_{k}.png'))
        names.append(f'card_{k}')
    im = Image.new('RGB', (640, 260), (16, 22, 32))
    q = ImageDraw.Draw(im)
    for i, k in enumerate('abc'):
        q.rectangle([24 + 204 * i, 24, 208 + 204 * i, 236], outline=(84, 104, 132), width=4)
        q.text((116 + 204 * i, 96), k.upper(), font=font(88), fill=(206, 216, 230), anchor='mm')
        q.text((116 + 204 * i, 188), 'DUTY' if k == 'b' else 'STANDBY', font=font(28), fill=(130, 146, 170), anchor='mm')
    im.save(os.path.join(tex, 'sh_screen.png'))
    names.append('screen')
    mats = ''.join(f"""material SH/{x}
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
        texture sh_{x}.png
        filtering anisotropic
        max_anisotropy 8
      }}
    }}
  }}
}}

""" for x in names)
    open(os.path.join(scripts, 'sh.material'), 'w').write(mats)
    open(os.path.join(d, 'model.config'), 'w').write(
        '<?xml version="1.0"?><model><name>sh_materials</name><version>1.0</version>'
        '<sdf version="1.6">model.sdf</sdf><description>floor, panels and cards</description></model>\n')
    open(os.path.join(d, 'model.sdf'), 'w').write(
        '<?xml version="1.0"?><sdf version="1.6"><model name="sh_materials"><static>true</static>'
        '<link name="l"/></model></sdf>\n')


def furniture():
    out = []
    x, y, sx, sy = L.RACK
    out.append(static('rack', x, y, solid_box(sx, sy, 1.25) + box(sx, 0.08, 1.25, y=-0.05, z=0.625, rgb=DARK)
                      + box(sx, sy, 0.10, z=0.05, rgb=DARK) + box(sx - 0.08, 0.02, 0.62, z=0.84, rgb=(0.86, 0.88, 0.90))
                      + box(sx, 0.05, 0.03, y=0.02, z=0.50, rgb=STEEL)))
    for k, dx in (('a', -0.45), ('none', 0.0), ('c', 0.45)):
        out.append(moving(f'card_{k}', x + dx, y + 0.045, 0.80 - 20.0, plate(0.34, 0.476, (0, 0, 0, math.pi / 2, 0, math.pi), f'card_{k}')))
    x, y, sx, sy = L.DESK
    out.append(static('desk', x, y, solid_box(sx, sy, 0.80) + box(sx, sy, 0.05, z=0.60, rgb=(0.50, 0.42, 0.33))
                      + box(sx, 0.05, 0.58, y=-sy / 2 + 0.03, z=0.29, rgb=DARK) + box(1.10, 0.04, 0.46, y=-0.05, z=0.90, rgb=DARK)
                      + plate(1.04, 0.42, (0, -0.028, 0.90, math.pi / 2, 0, math.pi), 'screen')
                      + box(0.10, 0.08, 0.10, y=-0.06, z=0.65, rgb=DARK)))
    x, y, sx, sy = L.BENCH
    out.append(static('bench', x, y, solid_box(sx, sy, 0.62) + box(sx, sy, 0.06, z=0.59, rgb=(0.50, 0.42, 0.33))
                      + ''.join(box(0.07, 0.07, 0.56, x=a * (sx / 2 - 0.06), y=b * (sy / 2 - 0.06), z=0.28, rgb=DARK)
                                for a in (-1, 1) for b in (-1, 1))
                      + box(sx - 0.1, 0.03, 0.40, y=sy / 2 - 0.02, z=0.86, rgb=DARK)
                      + ''.join(box(0.03, 0.02, 0.24, x=-0.7 + 0.12 * i, y=sy / 2 - 0.05, z=0.86, rgb=STEEL) for i in range(5))))
    return ''.join(out)


def hall():
    out = []
    for name, x, y, sx, sy, h in L.boxes():
        if name.startswith('plinth') or name in ('rack', 'desk', 'bench'):
            continue
        if name.startswith('rail'):
            inner = solid_box(sx, sy, 0.30) + ''.join(tube(0.022, sx, z=z, axis='x', rgb=YELLOW) for z in (0.12, 0.50, 0.93))
            inner += ''.join(tube(0.026, 0.95, x=a, z=0.475, rgb=YELLOW) for a in (-sx / 2 + 0.05, 0, sx / 2 - 0.05))
            out.append(static(name, x, y, inner))
            continue
        if name.startswith('screen'):
            out.append(static(name, x, y, solid_box(sx, sy, h) + box(sx, sy, h, z=h / 2, rgb=STEEL) + box(sx + 0.01, sy, 0.025, z=h, rgb=YELLOW)))
            continue
        out.append(static(f'wall_{name}', x, y, solid_box(sx, sy, h) + box(sx, sy, h, z=h / 2, rgb=WALL_BODY)
                          + box(sx + 0.004, sy + 0.004, 0.02, z=h + 0.005, rgb=WALL_CAP)))
    for side, s in (('west', -1), ('east', 1)):
        h = L.WALL_H - 0.08
        leaf = (f'<collision name="c"><geometry><box><size>0.06 {L.DOOR_W} {h}</size></box></geometry></collision>'
                + box(0.06, L.DOOR_W, h, rgb=DOOR_LEAF) + box(0.08, L.DOOR_W, 0.03, z=h / 2, rgb=YELLOW))
        out.append(moving(f'door_{side}', s * (L.HALF_X + 0.11), L.DOOR_Y, L.WALL_H / 2, leaf))
    return ''.join(out)


def flat(name, x, y, sx, sy, z, material):
    return static(name, x, y, shape(f'<plane><normal>0 0 1</normal><size>{sx} {sy}</size></plane>', (0, 0, 0, 0, 0, 0), material), z=z)


def world_sdf(poses, state, rate):
    parts = [flat('floor', 0, 0, 2 * L.HALF_X, 2 * L.HALF_Y, 0.002, textured('floor')),
             flat('apron_w', -L.HALF_X - 1.6, L.DOOR_Y, 3.2, 2.4, 0.001, mat((0.30, 0.33, 0.38))),
             flat('apron_e', L.HALF_X + 1.6, L.DOOR_Y, 3.2, 2.4, 0.001, mat((0.30, 0.33, 0.38))),
             hall(), furniture()]
    for k, (x, y) in L.PUMPS.items():
        parts.append(pump(k, state))
        parts.append(static(f'mast_{k}', x + 0.70, y - 0.40, tube(0.02, 0.80, z=0.70, rgb=DARK)))
        parts.append(lamp(f'lamp_run_{k}', x + 0.70, y - 0.40, 1.16, GREEN, 0.07))
        parts.append(lamp(f'lamp_trip_{k}', x + 0.70, y - 0.40, 1.16, RED, 0.07))
    for i, (x, y) in enumerate(((-2.2, -5.2), (2.2, -5.2))):
        parts.append(static(f'beacon_{i}', x, y, tube(0.05, 0.16, z=1.18, rgb=DARK)))
    parts.append(moving('alarm', 0, 0, 1.33 - 20.0,
                        ''.join(shape('<sphere><radius>0.11</radius></sphere>', (x, -5.2, 0, 0, 0, 0), mat(RED, 1.0)) for x in (-2.2, 2.2))))
    for i in range(PUFFS):
        r = 0.09 + 0.05 * ((i * 7) % 5) / 4
        parts.append(moving(f'puff_{i}', 0, 0, -20.0, shape(f'<sphere><radius>{r:.3f}</radius></sphere>', (0, 0, 0, 0, 0, 0),
                                                            mat((0.88, 0.90, 0.93), 0.25), alpha=0.72)))
    if state == 'none':     # d brings its tools back
        case = box(0.24, 0.15, 0.12, z=0.06, rgb=(0.60, 0.16, 0.14), e=0.2) + box(0.12, 0.02, 0.03, z=0.135, rgb=DARK)
    else:
        case = valve()
    dx, dy, _ = poses['d']
    parts.append(moving('cargo', dx, dy, TRAY, case))
    for r in 'dn':
        x, y, _ = L.MARK['out_west' if r == 'd' else 'out_east']
        parts.append(static(f'dock_{r}', x, y, tube(0.32, 0.004, z=0.004, rgb=COLOUR[r])))
    inc = ''.join(f"""
    <include><uri>model://sh_{r}</uri><name>{r}</name><pose>{x:.4f} {y:.4f} 0.01 0 0 {yaw:.4f}</pose></include>"""
                  for r, (x, y, yaw) in poses.items())
    bx, by = L.BENCH[0], L.BENCH[1]
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="plant">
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
    <plugin name="plant" filename="libplant_plugin.so">
      <off>{state}</off><carrier>d</carrier><top>{TRAY}</top><bench>{bx - 0.25} {by - 0.08} 0.62 0 0 0.4</bench>
      <door>{L.DOOR_W}</door><puffs>{PUFFS}</puffs>
    </plugin>
  </world>
</sdf>
"""


def robot_model(out, r, noise):
    dst = os.path.join(out, 'models', f'sh_{r}')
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
    sdf = re.sub(r'<model name=["\']turtlebot3_waffle["\']>', f'<model name="sh_{r}">', sdf)
    sdf = sdf.replace('<!-- <namespace>/tb3</namespace> -->', f'<namespace>/{r}</namespace>')
    sdf = sdf.replace('<frame_name>base_scan</frame_name>', f'<frame_name>{r}/base_scan</frame_name>')
    sdf = sdf.replace('<odometry_frame>odom</odometry_frame>', f'<odometry_frame>{r}/odom</odometry_frame>')
    sdf = sdf.replace('<robot_base_frame>base_footprint</robot_base_frame>',
                      f'<robot_base_frame>{r}/base_footprint</robot_base_frame>')
    sdf = sdf.replace('<frame_name>imu_link</frame_name>', f'<frame_name>{r}/imu_link</frame_name>')
    open(p, 'w').write(sdf)
    cfg = os.path.join(dst, 'model.config')
    text = open(cfg).read()
    open(cfg, 'w').write(re.sub(r'<name>[^<]*</name>', f'<name>sh_{r}</name>', text, count=1))
    for must in ('<max>10.0</max>', '<samples>720</samples>', f'<namespace>/{r}</namespace>', f'{r}/odom',
                 f'{r}/base_scan', '<visual name="tray">'):
        assert must in sdf, f'{r}: {must} not set'
    assert 'type="camera"' not in sdf


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--state', required=True, choices=('a', 'c', 'none'))
    ap.add_argument('--formulation', required=True)
    ap.add_argument('--office', action='store_true')
    ap.add_argument('--loss', default='none', choices=('none', 'tell', 'answer'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--noise', type=float, default=0.01)
    ap.add_argument('--rate', type=float, default=1.0)
    a = ap.parse_args()
    rng = random.Random(f'{a.state}-{a.seed}')
    poses = {}
    for r in 'dn':
        x, y, h = T.origin(r, a.state)
        poses[r] = (x + rng.uniform(-0.03, 0.03), y + rng.uniform(-0.03, 0.03),
                    L.wrap(h + rng.uniform(-math.radians(3), math.radians(3))))
    os.makedirs(a.out, exist_ok=True)
    textures(a.out)
    for r in poses:
        robot_model(a.out, r, a.noise)
    open(os.path.join(a.out, 'world.sdf'), 'w').write(world_sdf(poses, a.state, a.rate))
    json.dump({'state': a.state, 'formulation': a.formulation, 'office': a.office, 'loss': a.loss, 'seed': a.seed,
               'noise': a.noise, 'rate': a.rate, 'poses': {r: [round(v, 4) for v in p] for r, p in poses.items()}},
              open(os.path.join(a.out, 'world.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
