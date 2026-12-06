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
The short link between the two robots, and what each has on its pad.

    link_node.py --state a --loss none|tell|answer

d says what it knows on /link, "d tell", and n is asked to read back, "n answer". An
utterance is carried only within REACH metres, and the one that --loss names is lost the
first time. What arrives is written on the hearer's pad: "heard=<state>" on /n/percept,
"answer=<state>" on /d/percept. What became of each utterance goes to /events for the
executor and the recorder, "tell=<state>|lost" and "answer=heard|lost|none"; no robot's
decision reads it. That nothing has come d finds out by waiting: "answer=lost" and
"answer=none" are published when steps.WAITED seconds have gone by without a read-back, the
same for both, and until then the action goes on. /air says at once what the link did, for
the recorder and the film alone. --state is d's own knowledge, and goes nowhere but into
what d says.
"""

import argparse
import math
import os
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from ament_index_python.packages import get_package_share_directory
sys.path.insert(0, os.path.join(get_package_share_directory('shift_handover_demo'), 'tools'))
import steps as T  # noqa: E402

REACH = 2.0
LATCHED = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Link(Node):

    def __init__(self, a):
        super().__init__('link', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.state, self.loss = a.state, a.loss
        self.at, self.pad = {}, {'d': None, 'n': None}
        for r in 'dn':
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.at.__setitem__(
                r, (m.pose.pose.position.x, m.pose.pose.position.y)), 5)
        self.to = {r: self.create_publisher(String, f'/{r}/percept', 50) for r in 'dn'}
        self.events = self.create_publisher(String, '/events', 50)
        self.air = self.create_publisher(String, '/air', 50)
        self.silence = None         # (when d's wait is over, what is then reported)
        self.create_timer(0.05, self.on_time)
        self.create_subscription(String, '/link', self.on_link, LATCHED)

    def say(self, pub, text):
        pub.publish(String(data=f'{text} {self.get_clock().now().nanoseconds * 1e-9:.2f}'))

    def on_time(self):
        if self.silence and self.get_clock().now().nanoseconds * 1e-9 >= self.silence[0]:
            self.say(self.events, self.silence[1])
            self.silence = None

    def nothing(self, what):
        self.silence = (self.get_clock().now().nanoseconds * 1e-9 + T.WAITED, what)

    def on_link(self, m):
        who, what = m.data.split()
        near = len(self.at) == 2 and math.dist(self.at['d'], self.at['n']) <= REACH
        lost = not near or self.loss == what
        if self.loss == what:
            self.loss = 'none'
        if what == 'tell':
            if not lost:
                self.pad['n'] = self.state
                self.say(self.to['n'], f'heard={self.state}')
            self.say(self.events, 'tell=' + ('lost' if lost else self.state))
            self.say(self.air, 'tell=' + ('lost' if lost else self.state))
        elif self.pad['n'] is None:
            self.nothing('answer=none')
        else:
            self.say(self.air, 'answer=' + ('lost' if lost else self.pad['n']))
            if lost:
                self.nothing('answer=lost')
            else:
                self.pad['d'] = self.pad['n']
                self.say(self.to['d'], f'answer={self.pad["n"]}')
                self.say(self.events, 'answer=heard')
        self.get_logger().info(f'{m.data}: {"lost" if lost else "carried"}; pads {self.pad}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--state', required=True)
    ap.add_argument('--loss', default='none', choices=('none', 'tell', 'answer'))
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    try:
        rclpy.spin(Link(a))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
