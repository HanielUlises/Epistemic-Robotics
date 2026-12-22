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
The technician of one run. The robots are told nothing of this node.

    technician_node.py --dir RUN

Moves as tools/technician.py has it: stays in a bay, goes from bay to bay, or keeps out of
the robots' sight as long as that can be done. Whoever is seen stands still; called out, by
"call" on /hall, they walk to the gate, which opens, and leave by it, and "out=yes" is said
on /events. If the machine is started with the technician inside, there is the warning of
three seconds before it moves: they stand and press the emergency stop of their aisle.
"""

import argparse
import json
import math
import os
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

sys.path.insert(0, os.path.join(get_package_share_directory('cleared_zone_demo'), 'tools'))
import layout as L  # noqa: E402
import technician as T  # noqa: E402

LATCHED = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
REACT = 1.5                     # s from the warning to the emergency stop
PACE = 0.9                      # m/s on the way out


class Technician(Node):

    def __init__(self, world):
        super().__init__('technician', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        f, self.kind = world['formulation'], world['behaviour']
        self.mind = {'walk': lambda: T.Walker(f, world['seed'], world['technician']), 'evader': lambda: T.Evader(f)}.get(self.kind, lambda: None)()
        self.doors = world['doors']
        self.at, self.robots, self.team = None, {}, list(world['poses'])
        self.mode, self.way, self.planned, self.warned, self.through = 'work', [], -1.0, None, False
        self.go = self.create_publisher(String, '/technician/go', 10)
        self.hall = self.create_publisher(String, '/hall', LATCHED)
        self.events = self.create_publisher(String, '/events', 50)
        for r in self.team:
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.on_odom(r, m), 10)
        self.create_subscription(String, '/technician/state', self.on_state, 10)
        self.create_subscription(String, '/events', self.on_event, 50)
        self.create_subscription(String, '/hall', self.on_order, LATCHED)
        self.create_subscription(String, '/hall/state', self.on_hall, LATCHED)

    def sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, r, m):
        q = m.pose.pose.orientation
        self.robots[r] = (m.pose.pose.position.x, m.pose.pose.position.y,
                          math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_event(self, m):
        # seen where they stand they stop; a robot that takes something else for them stops nobody
        if m.data.startswith('seen=yes') and self.mode == 'work' and self.at:
            x, y = (float(k) for k in m.data.split()[3:5])
            if math.dist(self.at, (x, y)) <= 1.0:
                self.mode = 'held'

    def on_order(self, m):
        if m.data.startswith('call') and self.mode == 'held':
            self.mode = 'leave'
            self.hall.publish(String(data='gate open'))

    def on_hall(self, m):
        if m.data.startswith('machine=starting') and self.mode in ('work', 'held') and self.kind != 'gone':
            self.mode, self.warned = 'warned', self.sim()

    def on_state(self, m):
        part = m.data.split()
        if len(part) < 4 or len(self.robots) < len(self.team):
            return
        self.at, t = (float(part[0]), float(part[1])), self.sim()
        x, y, v = (*self.at, 0.0)
        if self.mode == 'work' and self.mind is not None:
            x, y, v = self.mind.go(t, self.at) if self.kind == 'walk' else self.mind.go(self.robots, self.at)
        elif self.mode == 'leave':
            x, y, v = self.leave(t)
        elif self.mode == 'warned' and t - self.warned >= REACT:
            self.mode = 'stopped'
            self.hall.publish(String(data='estop'))
        self.go.publish(String(data=f'{x:.3f} {y:.3f} {v:.2f}'))

    def leave(self, t):
        """To the gate round the robots, and through it."""
        x, y = self.at
        door = (0.0, -L.HALF_Y + 0.40)
        self.through = self.through or math.dist(self.at, door) < 0.15
        if self.through:
            if math.dist(self.at, L.OUT) < 0.15:
                self.mode = 'out'
                self.hall.publish(String(data='gate shut'))
                self.events.publish(String(data=f'out=yes {t:.2f}'))
                return x, y, 0.0
            return (*L.OUT, PACE)
        if t - self.planned > 0.8 or not self.way:
            self.planned = t
            for room in (0.5, 0.35, None):
                blocked = [p[:2] for p in self.robots.values()] if room else []
                self.way = (T.path(self.at, door, self.doors, blocked, room or 0.0) or [])[1:]
                if self.way:
                    break
        while len(self.way) > 1 and math.dist(self.at, self.way[0]) < 0.12:
            self.way.pop(0)
        return (*(self.way[0] if self.way else door), PACE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    try:
        rclpy.spin(Technician(json.load(open(os.path.join(a.dir, 'world.json')))))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
