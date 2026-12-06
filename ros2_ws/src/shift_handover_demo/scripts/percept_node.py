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
What the night robot reads by itself, on /n/percept while it stands where it can.

    percept_node.py

valve-<k>=off|fitted  from its own laser, standing at the mark behind pump k: a relief valve
                      crosses the laser's plane within half a metre of the pump's face,
                      and an open line does not. The rule wants 8 returns on the valve's
                      box for "fitted", and 8 on the plinth behind it for "off".
rack=a|c|none         the permits in the rack of suspended work, standing before it.
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

import os
import sys

from ament_index_python.packages import get_package_share_directory
sys.path.insert(0, os.path.join(get_package_share_directory('shift_handover_demo'), 'tools'))
import layout as L  # noqa: E402

LATCHED = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
AT, WANTED = 0.25, 8


class Percept(Node):

    def __init__(self):
        super().__init__('percept_n', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.pose, self.cards = None, 'none'
        self.create_subscription(Odometry, '/n/odom', self.on_odom, 5)
        self.create_subscription(LaserScan, '/n/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/plant/state', self.on_plant, LATCHED)
        self.pub = self.create_publisher(String, '/n/percept', 50)
        self.last = 0.0

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_plant(self, m):
        if m.data.startswith('card='):
            self.cards = m.data.split()[0].split('=')[1]

    def at(self, mark):
        x, y, h = L.MARK[mark]
        return self.pose is not None and math.dist(self.pose[:2], (x, y)) < AT and abs(L.wrap(self.pose[2] - h)) < 0.15

    def say(self, text):
        self.pub.publish(String(data=f'{text} {self.get_clock().now().nanoseconds * 1e-9:.2f}'))

    def on_scan(self, m):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.pose is None or t - self.last < 0.5:
            return
        if self.at('rack'):
            self.last = t
            self.say(f'rack={self.cards}')
        for k in ('a', 'c'):
            if not self.at(f'rear_{k}'):
                continue
            x, y, h = self.pose
            _, vx, vy, sx, sy, _ = L.valve_box(k)
            px, py = L.PUMPS[k]
            on_valve = on_plinth = 0
            for i, r in enumerate(m.ranges):
                if not math.isfinite(r) or r < m.range_min or r > 2.0:
                    continue
                a = h + m.angle_min + i * m.angle_increment
                u = x - 0.064 * math.cos(h) + r * math.cos(a)
                v = y - 0.064 * math.sin(h) + r * math.sin(a)
                if abs(u - vx) < sx / 2 + 0.03 and abs(v - vy) < sy / 2 + 0.03:
                    on_valve += 1
                elif abs(u - vx) < sx / 2 and abs(v - (py + L.PLINTH[1] / 2)) < 0.06:
                    on_plinth += 1
            self.last = t
            if on_valve >= WANTED or on_plinth >= WANTED:
                self.say(f'valve-{k}={"fitted" if on_valve >= WANTED else "off"}')


def main():
    rclpy.init()
    try:
        rclpy.spin(Percept())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
