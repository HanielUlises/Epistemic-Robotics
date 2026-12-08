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
One run of the shift handover, headless.

    ros2 launch shift_handover_demo shift_handover_launch.py dir:=RUN

RUN holds the world make_world.py wrote, and with it the case: the valve that is off, the
formulation, whether the night round takes in the safety office and what the link loses.
What runs:

  gzserver      the plant and the two robots, with plant_plugin
  robot_node    one per robot and action, with that action's steps from tools/steps.py
  percept_node  what n reads by itself, from its own laser or before the rack
  link_node     the short link between the robots
  plansys2      the bringup: the AletheiaPlanSolver with tools/plan.py as its planner,
                the epistemic executor and its epistemic state
  recorder.py   actions, poses, what is read, said and done to the plant, to RUN
  mission.py    plans and executes; the launch ends when it does

The state d leaves the hall in goes to d's steps and to d's end of the link, and to nothing
of n's: n has it from a card, a voice or its own laser, or not at all.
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

PACKAGE = 'shift_handover_demo'
SHARE = get_package_share_directory(PACKAGE)
sys.path.insert(0, os.path.join(SHARE, 'tools'))
import model as M  # noqa: E402
import shift as S  # noqa: E402
import steps as T  # noqa: E402

SYSTEM_CASCADE = '/opt/ros/humble/lib/librclcpp_cascade_lifecycle.so'
PLANK = os.environ.get('PLANK', os.path.expanduser('~/plank/build/plank'))
LIBRARY = os.environ.get('PLANK_LIB', os.path.expanduser('~/plank/benchmarks/libraries/intermediate.epddl'))


def cascade():
    return {'LD_PRELOAD': SYSTEM_CASCADE} if os.path.exists(SYSTEM_CASCADE) else {}


def ground(run, state, formulation):
    """The task of a hall left in this state, both of n's possible rounds designated."""
    epddl = os.path.join(SHARE, 'epddl')
    name = M.name(state, formulation)
    subprocess.run([PLANK, 'export', '-d', os.path.join(epddl, 'shift-handover.epddl'), '-p',
                    os.path.join(epddl, 'instances', f'{name}.epddl'), '-l', LIBRARY,
                    os.path.join(epddl, 'shift-handover-lib.epddl'), '-o', os.path.join(run, 'task')],
                   check=True, capture_output=True)
    return os.path.join(run, 'task', f'{name}.json')


# the vocabulary's action, the robot, its second argument and the epistemic action's events
PERFORMERS = [('stow', 'd', ('',), None), ('write', 'd', ('',), 'write'), ('leave', 'd', ('',), None),
              ('meet', 'd', ('',), None), ('meet', 'n', ('',), None), ('tell', 'd', ('',), 'tell'),
              ('arrive', 'n', ('',), None), ('round', 'n', ('',), 'round'), ('answer', 'n', ('',), 'answer'),
              ('trip', 'n', ('',), None), ('inspect', 'n', ('a', 'c'), 'inspect'), ('start', 'n', ('a', 'c'), 'start')]


def performers(world):
    f, state = world['formulation'], world['state']
    scripts = T.scripts(f, state, world['office'])
    out = []
    for action, r, keys, sensed in PERFORMERS:
        for k in keys:
            a = f'{action}_{r}' if action == 'meet' else f'{action}-{k}' if k else action
            if a not in scripts:
                continue
            arg = f'pump_{k}' if k else ''
            params = {'action_name': action, 'prefix': f'/{r}',
                      'specialized_arguments': [f'robot_{r}', arg] if k else [f'robot_{r}'],
                      'scripts': [f'{arg}|' + ';'.join(scripts[a])], 'use_sim_time': True}
            if action == 'write':       # d knows what it has written
                params['scripts'] = [f'{arg}|' + ';'.join(scripts[a] + [f'await card 5.0 {state}'])]
            if sensed:
                params['outcomes'] = [f'{ev[6:] if ev.startswith("reads-") else ev}|e-{a}-{ev}' for ev in S.EVENTS[a]]
            out.append(Node(package=PACKAGE, executable='robot_node', name=f'{a.replace("-", "_")}_{r}', output='screen',
                            additional_env=cascade(), parameters=[params]))
    return out


def build(context):
    run = LaunchConfiguration('dir').perform(context)
    world = json.load(open(os.path.join(run, 'world.json')))
    formulation, state = world['formulation'], world['state']
    assert formulation in S.FORMULATIONS, formulation

    tb3 = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')
    models = ':'.join([os.path.join(run, 'models'), tb3, os.environ.get('GAZEBO_MODEL_PATH', '')])
    plugins = ':'.join([os.path.join(get_package_prefix(PACKAGE), 'lib'), os.environ.get('GAZEBO_PLUGIN_PATH', '')])
    actions = [ExecuteProcess(
        cmd=['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so',
             os.path.join(run, 'world.sdf')],
        additional_env={'GAZEBO_MODEL_PATH': models, 'GAZEBO_PLUGIN_PATH': plugins}, output='screen')]

    actions += performers(world)
    actions.append(Node(package=PACKAGE, executable='percept_node.py', name='percept_n', output='screen'))
    actions.append(Node(package=PACKAGE, executable='link_node.py', name='link', output='screen',
                        arguments=['--state', state, '--loss', world['loss']]))

    task = ground(run, state, formulation)
    solver = f'--state {state} --formulation {formulation}'
    params = {
        'plansys2': {'ros__parameters': {'use_real_time': False}},
        'planner_client': {'ros__parameters': {'plan_solver_timeout': 120.0}},
        'domain_expert': {'ros__parameters': {'POPF': {'output_dir': run}}},
        'planner': {'ros__parameters': {
            'plan_solver_timeout': 120.0, 'plan_solver_plugins': ['ALETHEIA'],
            'ALETHEIA': {'plugin': 'plansys2/AletheiaPlanSolver',
                         'command': os.path.join(SHARE, 'tools', 'plan.py'), 'arguments': solver,
                         'output_dir': run, 'task_file': task,
                         'action_mapping': os.path.join(SHARE, 'pddl', 'shift-handover-mapping.json'),
                         'conditional_plan': 'policy'}}},
        'executor': {'ros__parameters': {'bt_builder_plugin': 'EpistemicBTBuilder',
                                         'bt_node_plugins': ['libplansys2_epistemic_bt_nodes.so']}},
        # d leaves while n comes in
        'epistemic_bt_builder': {'ros__parameters': {'parallel_dispatch': True}},
        'epistemic_state': {'ros__parameters': {'task_file': task}}}
    filled = os.path.join(run, 'params.yaml')
    open(filled, 'w').write(yaml.safe_dump(params, sort_keys=False))
    bringup = os.path.join(get_package_share_directory('plansys2_bringup'), 'launch',
                           'plansys2_bringup_launch_monolithic.py')
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup),
        launch_arguments={'model_file': os.path.join(SHARE, 'pddl', 'shift-handover-vocabulary.pddl'),
                          'params_file': filled, 'epistemic_state': 'True',
                          'epistemic_perception': 'False'}.items()))
    mission = Node(package=PACKAGE, executable='mission.py', name='shift_handover_mission', output='screen',
                   arguments=['--dir', run])
    recorder = Node(package=PACKAGE, executable='recorder.py', name='shift_handover_recorder', output='screen',
                    arguments=['--dir', run])
    done = RegisterEventHandler(OnProcessExit(
        target_action=mission, on_exit=lambda e, c: [EmitEvent(event=Shutdown(reason='mission over'))]))
    return actions + [recorder, mission, done]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dir'),
        OpaqueFunction(function=build),
    ])
