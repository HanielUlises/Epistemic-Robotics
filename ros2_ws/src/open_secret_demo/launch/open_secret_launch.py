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
One run of a secret told in the open, headless.

    ros2 launch open_secret_demo open_secret_launch.py dir:=RUN formulation:=drawn draw:=0

RUN holds the world make_world.py wrote. What runs:

  gzserver      the hall, its crates and the three robots
  watch_node    one per robot, on its own laser and nothing else
  drive_node    a: (tour a t) and (fetch a k); b: (reply b) and (fetch b k); c: (leave c)
  plansys2      the bringup: the AletheiaPlanSolver with tools/plan.py as its planner,
                the epistemic executor and its epistemic state
  recorder.py   actions, poses, what each watcher makes out, to RUN
  mission.py    plans and executes; the launch ends when it does

a's hand goes to a's planner and a's watcher, b's to b's watcher, c's bay to c's
watcher and c's drive; none goes to anyone else.
"""

import json
import os
import subprocess
import sys

import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, \
    OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'open_secret_demo'
SHARE = get_package_share_directory(PACKAGE)
sys.path.insert(0, os.path.join(SHARE, 'tools'))
import deals as D  # noqa: E402
import layout as L  # noqa: E402
import model as M  # noqa: E402

SYSTEM_CASCADE = '/opt/ros/humble/lib/librclcpp_cascade_lifecycle.so'
PLANK = os.environ.get('PLANK', os.path.expanduser('~/plank/build/plank'))
LIBRARY = os.environ.get('PLANK_LIB', os.path.expanduser('~/plank/benchmarks/libraries/intermediate.epddl'))


def cascade():
    return {'LD_PRELOAD': SYSTEM_CASCADE} if os.path.exists(SYSTEM_CASCADE) else {}


def ground(run, hand, secret):
    """The task of a's hand: a's own epistemic model of the hall, the four deals it allows designated."""
    epddl = os.path.join(SHARE, 'epddl')
    name = M.problem_name(hand, secret)
    problem = os.path.join(run, f'{name}.epddl')
    open(problem, 'w').write(M.problem(hand, secret))
    subprocess.run([PLANK, 'export', '-d', os.path.join(epddl, 'open-secret.epddl'), '-p', problem,
                    '-l', LIBRARY, os.path.join(epddl, 'open-secret-lib.epddl'),
                    '-o', os.path.join(run, 'task')], check=True, capture_output=True)
    return os.path.join(run, 'task', f'{name}.json')


def build(context):
    run = LaunchConfiguration('dir').perform(context)
    formulation = LaunchConfiguration('formulation').perform(context)
    draw = int(LaunchConfiguration('draw').perform(context))
    assert formulation in D.FORMULATIONS, formulation
    world = json.load(open(os.path.join(run, 'world.json')))
    own = {'a': world['a'], 'b': world['b'], 'c': [world['c']]}
    hand = tuple(world['a'])

    tb3 = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')
    models = ':'.join([os.path.join(run, 'models'), tb3, os.environ.get('GAZEBO_MODEL_PATH', '')])
    plugins = ':'.join([os.path.join(get_package_prefix(PACKAGE), 'lib'), os.environ.get('GAZEBO_PLUGIN_PATH', '')])
    actions = [ExecuteProcess(
        cmd=['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so',
             os.path.join(run, 'world.sdf')],
        additional_env={'GAZEBO_MODEL_PATH': models, 'GAZEBO_PLUGIN_PATH': plugins}, output='screen')]

    for r in L.ROBOTS:
        actions.append(Node(package=PACKAGE, executable='watch_node.py', name=f'watch_{r}', output='screen',
                            arguments=['--robot', r, '--formulation', formulation, '--own', *map(str, own[r])]))
    floor = {'mark_x': [L.MARK[k][0] for k in L.BAYS], 'mark_y': [L.MARK[k][1] for k in L.BAYS],
             'crate_x': [L.CRATES[k][0] for k in L.BAYS], 'crate_y': [L.CRATES[k][1] for k in L.BAYS],
             'stop': D.STOP, 'out_y': L.OUT_Y, 'wall_y': -L.WALL_R, 'use_sim_time': True}
    for r, kind, args in (('a', 'tour', ['a', '']), ('a', 'fetch', ['a', '']), ('b', 'reply', ['b']),
                          ('b', 'fetch', ['b', '']), ('c', 'leave', ['c'])):
        params = dict(floor, action_name=kind, robot=r, kind=kind, specialized_arguments=args,
                      dock=[float(v) for v in (*L.DOCK[r], L.FACING[r])])
        if kind in ('tour', 'reply'):
            params.update(keep=L.KEEP, detour=L.DETOUR)
        if kind == 'leave':
            params['own_bay'] = world['c']
        actions.append(Node(package=PACKAGE, executable='drive_node', name=f'{kind}_{r}', output='screen',
                            additional_env=cascade(), parameters=[params]))

    task = ground(run, hand, formulation != 'direct')
    solver = f'--hand {" ".join(map(str, hand))} --formulation {formulation} --draw {draw}'
    params = {
        'plansys2': {'ros__parameters': {'use_real_time': False}},
        'planner_client': {'ros__parameters': {'plan_solver_timeout': 120.0}},
        'domain_expert': {'ros__parameters': {'POPF': {'output_dir': run}}},
        'planner': {'ros__parameters': {
            'plan_solver_timeout': 120.0, 'plan_solver_plugins': ['ALETHEIA'],
            'ALETHEIA': {'plugin': 'plansys2/AletheiaPlanSolver',
                         'command': os.path.join(SHARE, 'tools', 'plan.py'), 'arguments': solver,
                         'output_dir': run, 'task_file': task,
                         'action_mapping': os.path.join(SHARE, 'pddl', 'open-secret-mapping.json'),
                         'conditional_plan': 'policy'}}},
        'executor': {'ros__parameters': {'bt_builder_plugin': 'EpistemicBTBuilder',
                                         'bt_node_plugins': ['libplansys2_epistemic_bt_nodes.so']}},
        # a and b take the crates at the same time
        'epistemic_bt_builder': {'ros__parameters': {'parallel_dispatch': True}},
        'epistemic_state': {'ros__parameters': {'task_file': task}}}
    filled = os.path.join(run, 'params.yaml')
    open(filled, 'w').write(yaml.safe_dump(params, sort_keys=False))
    bringup = os.path.join(get_package_share_directory('plansys2_bringup'), 'launch',
                           'plansys2_bringup_launch_monolithic.py')
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup),
        launch_arguments={'model_file': os.path.join(SHARE, 'pddl', 'open-secret-vocabulary.pddl'),
                          'params_file': filled, 'epistemic_state': 'True',
                          'epistemic_perception': 'False'}.items()))
    mission = Node(package=PACKAGE, executable='mission.py', name='open_secret_mission', output='screen',
                   arguments=['--dir', run, '--formulation', formulation, '--draw', str(draw),
                              '--hand', *map(str, hand)])
    recorder = Node(package=PACKAGE, executable='recorder.py', name='open_secret_recorder', output='screen',
                    arguments=['--dir', run, '--robots', *L.ROBOTS])
    json.dump(dict(world, formulation=formulation, draw=draw), open(os.path.join(run, 'launch.json'), 'w'), indent=1)
    done = RegisterEventHandler(OnProcessExit(
        target_action=mission, on_exit=lambda e, c: [EmitEvent(event=Shutdown(reason='mission over'))]))
    return actions + [recorder, mission, done]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dir'),
        DeclareLaunchArgument('formulation', default_value='drawn'),
        DeclareLaunchArgument('draw', default_value='0'),
        OpaqueFunction(function=build),
    ])
