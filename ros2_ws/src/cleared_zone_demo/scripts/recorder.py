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
Records one run of the cleared zone. It observes and never acts.

    recorder.py --dir RUN

RUN/actions.csv  every change of state of an action of the policy, as the
                 executor publishes it on /action_execution_info;
RUN/pose.csv     the robots' poses from the simulator's odometry, which is
                 the world pose, at 5 Hz each;
RUN/person.csv   where the technician is, at 5 Hz;
RUN/lines.csv    every line said to a robot, to everybody, to the hall and by it;
RUN/state.csv    every change of the epistemic state: its size and the zones the
                 technician may be in at its designated worlds, from
                 epistemic_state/state.
"""

import argparse
import csv
import json
import math
import os
import struct
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from plansys2_msgs.msg import ActionExecutionInfo
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

STATUS = {1: 'NOT_EXECUTED', 2: 'EXECUTING', 3: 'FAILED', 4: 'SUCCEEDED', 5: 'CANCELLED'}
LATCHED = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Recorder(Node):

    def __init__(self, run):
        super().__init__('cleared_zone_recorder', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])

        def table(name, header):
            w = csv.writer(open(os.path.join(run, name), 'w', newline='', buffering=1))
            w.writerow(header)
            return w
        self.actions = table('actions.csv', ['t_sim', 't_wall', 'action', 'arguments', 'status', 'outcome',
                                             'message'])
        self.pose = table('pose.csv', ['t_sim', 't_wall', 'robot', 'x', 'y', 'yaw'])
        self.lines = table('lines.csv', ['t_sim', 't_wall', 'topic', 'line'])
        self.state = table('state.csv', ['t_sim', 't_wall', 'worlds', 'designated', 'possible'])
        self.last_state = None
        self.last_status = {}
        self.last_raw = {}
        self.last_pose = {}
        # The executor sends the state of every action of the policy at every tick, some 1500
        # messages a second. A node of their own, which nobody spins, keeps them out of the
        # wait set; read() empties the queue instead.
        self.apart = Node('cleared_zone_recorder_actions')
        self.executions = self.apart.create_subscription(
            ActionExecutionInfo, '/action_execution_info', self.on_raw_action, 2000, raw=True)
        for r in 'ab':
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.on_odom(r, m), 10)
        for topic, qos in (('/a/percept', 50), ('/b/percept', 50), ('/events', 50), ('/hall', LATCHED), ('/hall/state', LATCHED)):
            self.create_subscription(String, topic, lambda m, t=topic: self.on_line(t, m), qos)
        self.person = table('person.csv', ['t_sim', 't_wall', 'x', 'y'])
        self.create_subscription(String, '/technician/state', self.on_person, 10)
        self.create_subscription(String, '/epistemic_state/state', self.on_state, QoSProfile(
            depth=5, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def read(self):
        with self.executions.handle:
            while True:
                got = self.executions.handle.take_message(ActionExecutionInfo, True)
                if got is None:
                    return
                self.on_raw_action(got[0])

    def on_raw_action(self, raw):
        """Only a change of status is deserialized: the status and the action's full name are
        read from the serialized message."""
        n = struct.unpack_from('<I', raw, 24)[0]
        name, status = raw[28:28 + n], raw[4]
        if self.last_raw.get(name) != status:
            self.last_raw[name] = status
            self.on_action(deserialize_message(raw, ActionExecutionInfo))

    def on_action(self, m):
        key = (m.action_full_name or m.action, tuple(m.arguments))
        status = STATUS.get(m.status, str(m.status))
        if status == 'NOT_EXECUTED' or self.last_status.get(key) == status:
            return
        self.last_status[key] = status
        self.actions.writerow([f'{self.sim():.2f}', f'{time.time():.3f}', m.action, ' '.join(m.arguments), status,
                               m.outcome, m.message_status])

    def on_line(self, topic, m):
        key, value = (topic, m.data.split()[0]), m.data
        # a sight is repeated until the technician is out: the first of each is kept
        if topic not in ('/hall', '/hall/state') and key in self.last_status:
            return
        self.last_status[key] = value
        self.lines.writerow([f'{self.sim():.2f}', f'{time.time():.3f}', topic, value])

    def on_state(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        model = d.get('model') or {}
        labels = model.get('labels', {})
        where = {next((x[3:] for x in labels.get(w, ()) if x.startswith('in-')), 'out' if 'out' in labels.get(w, ()) else 'found')
                 for w in model.get('designated', ())}
        key = (d.get('worlds'), d.get('designated'), ' '.join(sorted(where)))
        if key != self.last_state:
            self.last_state = key
            self.state.writerow([f'{self.sim():.2f}', f'{time.time():.3f}', *key])

    def on_person(self, m):
        t, part = self.sim(), m.data.split()
        if len(part) >= 4 and t - self.last_pose.get('person', -1.0) >= 0.2:
            self.last_pose['person'] = t
            self.person.writerow([f'{t:.2f}', f'{time.time():.3f}', part[0], part[1]])

    def on_odom(self, r, m):
        t = self.sim()
        if t - self.last_pose.get(r, -1.0) < 0.2:
            return
        self.last_pose[r] = t
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose.writerow([f'{t:.2f}', f'{time.time():.3f}', r, f'{m.pose.pose.position.x:.3f}',
                            f'{m.pose.pose.position.y:.3f}', f'{yaw:.3f}'])


def main():
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    a = ap.parse_args(argv)
    rclpy.init()
    node = Recorder(a.dir)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            node.read()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
