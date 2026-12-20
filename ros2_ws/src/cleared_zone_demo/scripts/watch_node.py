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
What one robot sees of a person, from its own laser.

    watch_node.py --robot a

A return is somebody's if it comes from within the watcher's range and from nothing that is
known to stand in the hall: no wall, no machine cell, not the other robot. Three such
returns within half a metre, in two scans running, are a person. The line is
"found=yes" on /<robot>/percept, for the robot alone, and "seen=yes" on /events, for
everybody, with the time, the robot and the place; both are repeated until the technician
is out of the hall.

A scan waits until the poses round its own time have come: a base that turns at 1 rad/s and
is taken to be where it was 30 ms before has the wall four metres away 12 cm out of place.
"""

import argparse
import collections
import json
import math
import os
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

sys.path.insert(0, os.path.join(get_package_share_directory('cleared_zone_demo'), 'tools'))
import layout as L  # noqa: E402

LASER = -0.064                  # m, the laser's place on the base
KNOWN, OTHER = 0.12, 0.40       # m: a return this near a known thing, or the other robot's middle, is its
SLACK = 0.02                    # s of the base's turning, by which a far return may be out of place besides
WANTED, NEAR = 3, 0.5


class Watch(Node):

    def __init__(self, robot, world):
        super().__init__(f'watch_{robot}', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.robot, self.others = robot, [r for r in world['poses'] if r != robot]
        self.poses = {r: collections.deque(maxlen=60) for r in world['poses']}
        self.boxes = np.array([b[1:] for b in L.boxes(world['doors'])])
        for r in world['poses']:
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.on_odom(r, m), 20)
        self.create_subscription(LaserScan, f'/{robot}/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/events', self.on_event, 50)
        self.percept = self.create_publisher(String, f'/{robot}/percept', 50)
        self.events = self.create_publisher(String, '/events', 50)
        self.running, self.at, self.told, self.over = 0, None, -1.0, False
        self.waiting = collections.deque(maxlen=20)

    def on_event(self, m):
        self.over = self.over or m.data.startswith('out=yes')

    def on_odom(self, r, m):
        q = m.pose.pose.orientation
        self.poses[r].append((rclpy.time.Time.from_msg(m.header.stamp).nanoseconds * 1e-9, m.pose.pose.position.x,
                              m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                              m.twist.twist.angular.z))
        while self.waiting and all(p and p[-1][0] >= self.waiting[0][0] for p in self.poses.values()):
            self.look(*self.waiting.popleft())

    def pose(self, r, t):
        """Where robot r was at time t, between the two poses round it."""
        ps = self.poses[r]
        after = next((i for i in range(len(ps) - 1, -1, -1) if ps[i][0] <= t), None)
        if after is None:
            return ps[0][1:]
        if after == len(ps) - 1:
            return ps[-1][1:]
        p, q = ps[after], ps[after + 1]
        k = (t - p[0]) / max(q[0] - p[0], 1e-6)
        return p[1] + (q[1] - p[1]) * k, p[2] + (q[2] - p[2]) * k, p[3] + L.wrap(q[3] - p[3]) * k, p[4]

    def strangers(self, m, t):
        x, y, h, turning = self.pose(self.robot, t)
        r = np.asarray(m.ranges, dtype=float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        keep = np.isfinite(r) & (r > m.range_min) & (r < L.RANGE + 0.1)
        px, py = LASER + r[keep] * np.cos(a[keep]), r[keep] * np.sin(a[keep])
        near = np.hypot(px, py) < L.RANGE
        px, py = px[near], py[near]
        known = KNOWN + SLACK * abs(turning) * np.hypot(px, py)
        wx, wy = x + px * math.cos(h) - py * math.sin(h), y + px * math.sin(h) + py * math.cos(h)
        b = self.boxes
        dx = np.maximum(np.abs(wx[:, None] - b[:, 0]) - b[:, 2] / 2, 0.0)
        dy = np.maximum(np.abs(wy[:, None] - b[:, 1]) - b[:, 3] / 2, 0.0)
        alien = np.hypot(dx, dy).min(axis=1) > known
        alien &= (np.abs(wx) < L.HALF_X) & (np.abs(wy) < L.HALF_Y)
        for o in self.others:
            p = self.pose(o, t)
            alien &= np.hypot(wx - p[0], wy - p[1]) > OTHER
        return np.column_stack([wx[alien], wy[alien]])

    def on_scan(self, m):
        self.waiting.append((rclpy.time.Time.from_msg(m.header.stamp).nanoseconds * 1e-9, m))

    def look(self, t, m):
        if self.over:
            return
        if self.at is None:
            pts = self.strangers(m, t)
            best = max((pts[np.hypot(*(pts - p).T) < NEAR] for p in pts), key=len, default=pts)
            self.running = self.running + 1 if len(best) >= WANTED else 0
            if self.running < 2:
                return
            self.at = best.mean(axis=0)
            self.get_logger().info(f'{self.robot} sees somebody at {self.at.round(2)}, {len(best)} returns')
        if t - self.told < 0.4:
            return
        self.told = t
        self.percept.publish(String(data=f'found=yes {t:.2f}'))
        self.events.publish(String(data=f'seen=yes {t:.2f} {self.robot} {self.at[0]:.2f} {self.at[1]:.2f}'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--robot', required=True)
    ap.add_argument('--dir', required=True)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    try:
        rclpy.spin(Watch(a.robot, json.load(open(os.path.join(a.dir, 'world.json')))))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
