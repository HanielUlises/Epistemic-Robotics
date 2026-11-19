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
The world of one run of a secret told in the open.

    make_world.py --deal 124-3 --out DIR [--seed 0] [--noise 0.01] [--rate 1.0]

The deal names a's three bays and c's; the rest are b's. Writes DIR/world.sdf,
DIR/models/ and DIR/world.json. The hall is tools/layout.py's: seven walls, a
crate on a pallet under a grey cover in each bay, the bay's number on the floor
before it, the gate in the south wall. A crate's colour is its owner's, blue for
a, amber for b, red for c, and shows only once a robot has lifted its cover. The
robots are TurtleBot3 Waffles without their cameras, with a 10 m laser of 720
rays and a tray of their colour. The seed perturbs their poses by up to 0.03 m
and 3 degrees.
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

WAFFLE = '/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_waffle'
COLOUR = {'a': (0.10, 0.38, 0.90), 'b': (0.96, 0.62, 0.08), 'c': (0.84, 0.10, 0.16)}
WALL_BODY, WALL_CAP = (0.80, 0.80, 0.78), (0.17, 0.19, 0.24)
PALLET_WOOD, COVER_GREY = (0.52, 0.40, 0.27), (0.55, 0.57, 0.60)
GATE_LEAF = (0.36, 0.39, 0.44)
TRAY = 0.20                         # m above the floor: the crates ride on it
PALLET_H = 0.17                     # as high as the laser's plane


def col(rgb, a=1.0):
    return ' '.join(f'{c:.3f}' for c in rgb) + f' {a}'


def mat(rgb, emissive=0.0):
    e = f'<emissive>{col(tuple(c * emissive for c in rgb))}</emissive>' if emissive else ''
    return f'<material><ambient>{col(rgb)}</ambient><diffuse>{col(rgb)}</diffuse>{e}</material>'


def textured(name):
    return (f'<material><script><uri>model://os_materials/materials/scripts</uri>'
            f'<uri>model://os_materials/materials/textures</uri><name>OS/{name}</name></script></material>')


def solid(name, x, y, yaw, size, rgb, cap=None):
    sx, sy, sz = size
    top = '' if cap is None else f"""
        <visual name="cap"><cast_shadows>false</cast_shadows><pose>0 0 {sz + 0.005:.3f} 0 0 0</pose>
          <geometry><box><size>{sx + 0.004:.4f} {sy + 0.004:.4f} 0.02</size></box></geometry>{mat(cap)}</visual>"""
    return f"""
    <model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} 0 0 0 {yaw:.5f}</pose>
      <link name="link">
        <collision name="c"><pose>0 0 {sz / 2:.4f} 0 0 0</pose><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>
        <visual name="v"><cast_shadows>false</cast_shadows><pose>0 0 {sz / 2:.4f} 0 0 0</pose>
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>{mat(rgb)}</visual>{top}
      </link>
    </model>"""


def flat(name, x, y, yaw, sx, sy, z, material):
    return f"""
    <model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
      <link name="link"><visual name="v"><cast_shadows>false</cast_shadows>
        <geometry><plane><normal>0 0 1</normal><size>{sx:.4f} {sy:.4f}</size></plane></geometry>{material}</visual></link>
    </model>"""


def disc(name, x, y, r, rgb, z, emissive=0.0):
    return f"""
    <model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="link"><visual name="v"><cast_shadows>false</cast_shadows>
        <geometry><cylinder><radius>{r}</radius><length>0.004</length></cylinder></geometry>{mat(rgb, emissive)}</visual></link>
    </model>"""


def moving(name, x, y, z, yaw, size, visual, collide=False):
    """Kinematic, so that the crates plugin can put it where it likes."""
    sx, sy, sz = size
    c = '' if not collide else (f'<collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box>'
                                '</geometry></collision>')
    return f"""
    <model name="{name}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
      <link name="link"><kinematic>true</kinematic><gravity>false</gravity><inertial><mass>1.0</mass></inertial>{c}{visual}</link>
    </model>"""


def crate_visual(rgb):
    s = L.CRATE
    dark = tuple(0.55 * c for c in rgb)
    out = f"""
        <visual name="body"><cast_shadows>false</cast_shadows><geometry><box><size>{s} {s} {s}</size></box></geometry>{mat(rgb, 0.25)}</visual>"""
    for i, z in enumerate((-s / 2 + 0.015, s / 2 - 0.015)):
        out += f"""
        <visual name="rim{i}"><cast_shadows>false</cast_shadows><pose>0 0 {z:.4f} 0 0 0</pose>
          <geometry><box><size>{s + 0.012} {s + 0.012} 0.03</size></box></geometry>{mat(dark)}</visual>"""
    return out


def textures(out):
    """The floor, a dark polished slab with the heptagon and its chords inlaid, and the bays' numbers."""
    from PIL import Image, ImageDraw, ImageFont
    d = os.path.join(out, 'models', 'os_materials')
    tex, scripts = os.path.join(d, 'materials', 'textures'), os.path.join(d, 'materials', 'scripts')
    os.makedirs(tex, exist_ok=True)
    os.makedirs(scripts, exist_ok=True)
    n, half = 2048, 6.4
    img = Image.new('RGB', (n, n), (92, 98, 108))
    dr = ImageDraw.Draw(img)
    rng = random.Random(7)

    def px(p):
        return ((p[0] + half) / (2 * half) * n, (half - p[1]) / (2 * half) * n)
    tile = n / 16
    for i in range(16):
        for j in range(16):
            v = rng.randint(-3, 3)
            dr.rectangle([i * tile, j * tile, (i + 1) * tile, (j + 1) * tile],
                         fill=(92 + v, 98 + v, 108 + v), outline=(82, 88, 98), width=2)
    marks = [px(L.MARK[k]) for k in L.BAYS]
    for i in range(7):
        for j in range(i + 1, 7):
            dr.line([marks[i], marks[j]], fill=(112, 119, 130), width=3)
    r = L.MARK_R / (2 * half) * n
    c = px((0, 0))
    dr.ellipse([c[0] - r, c[1] - r, c[0] + r, c[1] + r], outline=(132, 140, 152), width=4)
    img.save(os.path.join(tex, 'os_floor.png'))
    font = None
    for f in ('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
              '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf'):
        if os.path.exists(f):
            font = ImageFont.truetype(f, 190)
            break
    names = ['floor']
    for k in L.BAYS:
        im = Image.new('RGB', (256, 256), (236, 238, 240))
        ImageDraw.Draw(im).text((128, 128), str(k), font=font, fill=(38, 44, 56), anchor='mm')
        im.save(os.path.join(tex, f'os_n{k}.png'))
        names.append(f'n{k}')
    mats = ''.join(f"""material OS/{x}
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
        texture os_{x}.png
        filtering anisotropic
        max_anisotropy 8
      }}
    }}
  }}
}}

""" for x in names)
    open(os.path.join(scripts, 'os.material'), 'w').write(mats)
    open(os.path.join(d, 'model.config'), 'w').write(
        '<?xml version="1.0"?><model><name>os_materials</name><version>1.0</version>'
        '<sdf version="1.6">model.sdf</sdf><description>floor and numbers</description></model>\n')
    open(os.path.join(d, 'model.sdf'), 'w').write(
        '<?xml version="1.0"?><sdf version="1.6"><model name="os_materials"><static>true</static>'
        '<link name="l"/></model></sdf>\n')


def world_sdf(poses, owner, rate):
    parts = [flat('floor', 0, 0, 0, 12.8, 12.8, 0.002, textured('floor')),
             flat('apron', 0, -8.2, 0, 3.0, 6.2, 0.001, mat((0.30, 0.33, 0.38)))]
    for i, (x, y, ln, yaw) in enumerate(L.walls()):
        size = (ln, L.WALL_T, L.WALL_H)
        if math.dist((x, y), L.GATE) > 0.05:
            parts.append(solid(f'wall_{i}', x, y, yaw, size, WALL_BODY, WALL_CAP))
    side = L.walls()[0][2]
    # the south wall: two stubs and the gate's leaves between them
    stub = (side - L.GATE_W) / 2
    for s in (-1, 1):
        parts.append(solid(f'wall_south_{"w" if s < 0 else "e"}', s * (L.GATE_W + stub) / 2, -L.WALL_R, 0,
                           (stub, L.WALL_T, L.WALL_H), WALL_BODY, WALL_CAP))
    for s, n in ((-1, 'west'), (1, 'east')):
        w = L.GATE_W / 2
        vis = f"""
        <visual name="v"><cast_shadows>false</cast_shadows><geometry><box><size>{w:.3f} 0.06 {L.WALL_H - 0.08:.3f}</size></box></geometry>{mat(GATE_LEAF)}</visual>
        <visual name="t"><cast_shadows>false</cast_shadows><pose>0 0 {(L.WALL_H - 0.08) / 2:.3f} 0 0 0</pose><geometry><box><size>{w:.3f} 0.08 0.03</size></box></geometry>{mat((0.93, 0.76, 0.20))}</visual>"""
        parts.append(moving(f'gate_{n}', s * w / 2, -L.WALL_R - 0.11, L.WALL_H / 2, 0, (w, 0.06, L.WALL_H - 0.08),
                            vis, collide=True))
    for k in L.BAYS:
        t = L.bay_angle(k)
        x, y = L.CRATES[k]
        parts.append(solid(f'pallet_{k}', x, y, t, (L.PALLET, L.PALLET, PALLET_H), PALLET_WOOD))
        parts.append(moving(f'crate_{k}', x, y, PALLET_H + 0.01 + L.CRATE / 2, t, (L.CRATE,) * 3,
                            crate_visual(COLOUR[owner[k]])))
        c = L.COVER
        cover = f"""
        <visual name="v"><cast_shadows>false</cast_shadows><geometry><box><size>{c} {c} {c}</size></box></geometry>{mat(COVER_GREY)}</visual>
        <visual name="n"><cast_shadows>false</cast_shadows><pose>0 0 {c / 2 + 0.003:.4f} 0 0 {-math.pi / 2:.4f}</pose>
          <geometry><plane><normal>0 0 1</normal><size>{c * 0.8} {c * 0.8}</size></plane></geometry>{textured(f'n{k}')}</visual>"""
        parts.append(moving(f'cover_{k}', x, y, PALLET_H + 0.005 + c / 2, t - math.pi, (c, c, c), cover))
        nx, ny = L.polar(L.MARK_R + 0.42, t)
        parts.append(flat(f'number_{k}', nx, ny, t - math.pi / 2, 0.36, 0.36, 0.006, textured(f'n{k}')))
        parts.append(disc(f'mark_{k}', *L.MARK[k], 0.20, (0.86, 0.88, 0.90), 0.005))
    for r in ('a', 'b'):
        parts.append(disc(f'dock_{r}', *L.DOCK[r], 0.30, COLOUR[r], 0.005))
    parts.append(disc('dock_c', 0, 0, 0.30, COLOUR['c'], 0.005))
    inc = ''.join(f"""
    <include><uri>model://os_{r}</uri><name>{r}</name><pose>{x:.4f} {y:.4f} 0.01 0 0 {yaw:.4f}</pose></include>"""
                  for r, (x, y, yaw) in poses.items())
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
    <plugin name="crates" filename="libcrates_plugin.so">
      <top>{TRAY}</top><size>{L.CRATE}</size><gate_width>{L.GATE_W}</gate_width>
    </plugin>
  </world>
</sdf>
"""


def robot_model(out, r, noise):
    dst = os.path.join(out, 'models', f'os_{r}')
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
        <geometry><box><size>0.035 0.20 0.012</size></box></geometry>{mat((0.95, 0.95, 0.95))}</visual>"""
    sdf = sdf.replace('<link name="base_link">', '<link name="base_link">' + tray, 1)
    sdf = re.sub(r'<model name=["\']turtlebot3_waffle["\']>', f'<model name="os_{r}">', sdf)
    sdf = sdf.replace('<!-- <namespace>/tb3</namespace> -->', f'<namespace>/{r}</namespace>')
    sdf = sdf.replace('<frame_name>base_scan</frame_name>', f'<frame_name>{r}/base_scan</frame_name>')
    sdf = sdf.replace('<odometry_frame>odom</odometry_frame>', f'<odometry_frame>{r}/odom</odometry_frame>')
    sdf = sdf.replace('<robot_base_frame>base_footprint</robot_base_frame>',
                      f'<robot_base_frame>{r}/base_footprint</robot_base_frame>')
    sdf = sdf.replace('<frame_name>imu_link</frame_name>', f'<frame_name>{r}/imu_link</frame_name>')
    open(p, 'w').write(sdf)
    cfg = os.path.join(dst, 'model.config')
    text = open(cfg).read()
    open(cfg, 'w').write(re.sub(r'<name>[^<]*</name>', f'<name>os_{r}</name>', text, count=1))
    for must in ('<max>10.0</max>', '<samples>720</samples>', f'<namespace>/{r}</namespace>', f'{r}/odom',
                 f'{r}/base_scan', '<visual name="tray">'):
        assert must in sdf, f'{r}: {must} not set'
    assert 'type="camera"' not in sdf


def parse(deal):
    a, c = deal.split('-')
    a, c = tuple(sorted(int(k) for k in a)), int(c)
    b = tuple(k for k in L.BAYS if k not in a and k != c)
    assert len(set(a)) == 3 and c not in a and len(b) == 3, deal
    return a, b, c


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--deal', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--noise', type=float, default=0.01)
    ap.add_argument('--rate', type=float, default=1.0)
    a = ap.parse_args()
    ha, hb, x = parse(a.deal)
    owner = {**{k: 'a' for k in ha}, **{k: 'b' for k in hb}, x: 'c'}
    rng = random.Random(f'{a.deal}-{a.seed}')
    poses = {r: (L.DOCK[r][0] + rng.uniform(-0.03, 0.03), L.DOCK[r][1] + rng.uniform(-0.03, 0.03),
                 L.wrap(L.FACING[r] + rng.uniform(-math.radians(3), math.radians(3)))) for r in L.ROBOTS}
    os.makedirs(a.out, exist_ok=True)
    textures(a.out)
    for r in poses:
        robot_model(a.out, r, a.noise)
    open(os.path.join(a.out, 'world.sdf'), 'w').write(world_sdf(poses, owner, a.rate))
    json.dump({'deal': a.deal, 'a': ha, 'b': hb, 'c': x, 'seed': a.seed, 'noise': a.noise, 'rate': a.rate,
               'poses': {r: [round(v, 4) for v in p] for r, p in poses.items()}},
              open(os.path.join(a.out, 'world.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
