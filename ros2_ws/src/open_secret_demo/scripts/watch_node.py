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
What a robot makes of what its own laser sees, in a secret told in the open.

    watch_node.py --robot c --own 5 --formulation drawn

It hears nothing but its robot's own /scan and /odom. While its robot stands
still, the returns inside the ring of marks, away from the middle where c stands,
are of whoever is driving there; their middle is followed, and a stop within
kNear of a mark for kStill seconds is a stop at that bay. The first journey is
a's: its stops, in order, are a tour, or under `direct` a visit to a's own bays.
The second is b's reply, and its one stop is c's bay.

The convention and the formulation's rule are known to every robot. From the
robot's own bays, the stops so far and the rule, the node keeps the hands a may
have and publishes, at every new stop and at the end of a journey, a line on
/<robot>/view, latched:

    t=<sim s> stops=<bays> done=<0|1> hands=<n> c=<k or 0> reply=<k or 0>
    odds=<bay:probability,...> certain=<bays>

`odds` are of a bay being a's. Nobody but the robot's own nodes, and the
recorder, listens to it.
"""

import argparse
import math
import os
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

sys.path.insert(0, os.path.join(get_package_share_directory('open_secret_demo'), 'tools'))
import deals as D  # noqa: E402
import layout as L  # noqa: E402

kRing = 3.95          # m: nothing that stands still in the hall is nearer the middle, c aside
kMiddle = 0.45        # m: and c is nearer than this
kNear = 0.45          # m: from a mark
kStill = 1.2          # s
kDrift = 0.10         # m: a robot that moves less than this in kStill stands still
kGone = 2.5           # s with nobody in the ring: the journey is over
LASER = -0.064        # m: the laser, ahead of the base


class Watch(Node):

    def __init__(self, a):
        super().__init__(f'watch_{a.robot}', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.robot, self.own = a.robot, tuple(sorted(a.own))
        self.formulation = a.formulation
        self.pose, self.speed = None, 1.0
        self.track, self.stops, self.journeys = [], [], []
        if self.robot == 'a':
            self.journeys.append(())        # its own, which its laser does not show it
        self.last_seen = None
        self.pub = self.create_publisher(String, f'/{a.robot}/view', QoSProfile(
            depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, f'/{a.robot}/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, f'/{a.robot}/scan', self.on_scan, qos_profile_sensor_data)

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        t = m.twist.twist
        self.speed = math.hypot(t.linear.x, t.linear.y) + 0.3 * abs(t.angular.z)

    def on_scan(self, m):
        if self.pose is None or len(self.journeys) >= 2:
            return
        if self.speed > 0.05:                       # its own robot is driving
            self.track.clear()
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        x0, y0, yaw = self.pose
        lx, ly = x0 + LASER * math.cos(yaw), y0 + LASER * math.sin(yaw)
        sx = sy = n = 0.0
        for i, r in enumerate(m.ranges):
            if not math.isfinite(r) or r <= m.range_min or r >= m.range_max:
                continue
            g = yaw + m.angle_min + i * m.angle_increment
            x, y = lx + r * math.cos(g), ly + r * math.sin(g)
            d = math.hypot(x, y)
            if d > kRing or (d < kMiddle and self.robot != 'c'):
                continue
            if math.hypot(x - x0, y - y0) < 0.3:
                continue
            sx, sy, n = sx + x, sy + y, n + 1
        if n == 0:
            if self.last_seen is not None and t - self.last_seen > kGone and self.stops:
                self.journeys.append(tuple(self.stops))
                self.stops = []
                self.last_seen = None
                self.track.clear()
                self.say(t)
            return
        self.last_seen = t
        x, y = sx / n, sy / n
        self.track = [p for p in self.track if t - p[0] <= kStill] + [(t, x, y)]
        if t - self.track[0][0] < 0.75 * kStill:
            return
        if max(math.hypot(x - px, y - py) for _, px, py in self.track) > kDrift:
            return
        k = min(L.BAYS, key=lambda j: math.dist((x, y), L.MARK[j]))
        if math.dist((x, y), L.MARK[k]) > kNear or (self.stops and self.stops[-1] == k):
            return
        self.stops.append(k)
        self.say(t)

    def weights(self):
        """The probability of what has been seen of a's journey, under each hand of a's."""
        done = bool(self.journeys)
        seen = self.journeys[0] if done else tuple(self.stops)
        w = {}
        for h, d in D.rule(self.formulation).items():
            p = sum(q for m, q in d.items() if (D.route(m) == seen if done else D.route(m)[:len(seen)] == seen))
            if p > 0:
                w[h] = p
        return w

    def say(self, t):
        done = len(self.journeys)
        reply = (self.journeys[1][0] if done > 1 else (self.stops[0] if done == 1 and self.stops else 0))
        if self.robot == 'a':               # it knows its own hand; b's stop tells it c's bay
            n, c, odds, sure = 1, reply, {}, []
        else:
            w = self.weights()
            keep = D.candidates(w, self.own) if any(not set(h) & set(self.own) for h in w) else {}
            n = len(keep)
            odds = D.odds(w, self.own) if keep else {}
            sure = D.certain(w, self.own) if keep else []
            c = 0
            if self.robot == 'b' and done and n == 1:
                (h,) = keep
                (c,) = [k for k in D.BAYS if k not in h and k not in self.own]
        stops = self.journeys[0] if done else self.stops
        msg = (f't={t:.2f} stops={"".join(map(str, stops))} done={int(done > 0)} hands={n} c={c} reply={reply} '
               f'odds={",".join(f"{k}:{p:.4f}" for k, p in sorted(odds.items()))} '
               f'certain={"".join(map(str, sure))}')
        self.pub.publish(String(data=msg))
        self.get_logger().info(msg)


def main():
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    ap = argparse.ArgumentParser()
    ap.add_argument('--robot', required=True)
    ap.add_argument('--own', type=int, nargs='+', required=True)
    ap.add_argument('--formulation', required=True, choices=D.FORMULATIONS)
    a = ap.parse_args(argv)
    D.rule(a.formulation)
    rclpy.init()
    node = Watch(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
