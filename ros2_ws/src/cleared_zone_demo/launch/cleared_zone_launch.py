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
One run of the cleared zone, headless.

    ros2 launch cleared_zone_demo cleared_zone_launch.py dir:=RUN

RUN holds the world make_world.py wrote, and with it the formulation, the technician's
behaviour and the seed. What runs:

  gzserver         the press hall, the robots and the technician, with hall_plugin
  robot_node       one per robot and action, with that action's steps from tools/course.py
  watch_node       one per robot: whether its own laser sees somebody
  technician_node  the technician, of whom the robots are told nothing
  plansys2         the bringup: the AletheiaPlanSolver with tools/plan.py as its planner,
                   the epistemic executor and its epistemic state
  recorder.py      actions, poses, sights, what is said to the hall and by it, to RUN
  mission.py       plans and executes; the launch ends when it does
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

PACKAGE = 'cleared_zone_demo'
SHARE = get_package_share_directory(PACKAGE)
sys.path.insert(0, os.path.join(SHARE, 'tools'))
import course as C  # noqa: E402
import make_pddl as P  # noqa: E402

SYSTEM_CASCADE = '/opt/ros/humble/lib/librclcpp_cascade_lifecycle.so'
PLANK = os.environ.get('PLANK', os.path.expanduser('~/plank/build/plank'))
LIBRARY = os.environ.get('PLANK_LIB', os.path.expanduser('~/plank/benchmarks/libraries/intermediate.epddl'))


def cascade():
    return {'LD_PRELOAD': SYSTEM_CASCADE} if os.path.exists(SYSTEM_CASCADE) else {}


def ground(run, formulation):
    """The task: the technician may be in any zone the robots do not see at the start, or out."""
    epddl, name = os.path.join(SHARE, 'epddl'), 'one-patrol' if formulation == 'one' else formulation
    subprocess.run([PLANK, 'export', '-d', os.path.join(epddl, f'cleared-zone-{formulation}.epddl'), '-p',
                    os.path.join(epddl, 'instances', f'{name}.epddl'), '-l', LIBRARY,
                    os.path.join(epddl, 'cleared-zone-lib.epddl'), '-o', os.path.join(run, 'task')],
                   check=True, capture_output=True)
    return os.path.join(run, 'task', f'{name}.json')


def performers(formulation):
    """One node per robot and action: the legs of its course, seeing the technician out, the start."""
    out = []
    for r in C.TEAM[formulation]:
        scripts, outcomes = [], []
        for _, who, u, v, p, q in C.legs(formulation):
            if who != r:
                continue
            key, event = P.leg(u, v), 'e-' + C.leg_name(formulation, r, u, v).split('_')[0]
            scripts.append(f'{key}|' + ';'.join(C.script(formulation, p, q)))
            outcomes += [f'{key}/no|{event}-clear', f'{key}/yes|{event}-found']
        plain = {'see_out': 'say /hall call;await out 180.0', 'start': 'say /hall start;await machine 10.0',
                 'refuse': 'say /hall refuse;await start 10.0'}
        for action, params in (('drive', {'scripts': sorted(set(scripts)), 'outcomes': sorted(set(outcomes))}),
                               *((a, {'scripts': ['|' + s]}) for a, s in plain.items())):
            if action == 'refuse' and formulation != 'one':
                continue
            out.append(Node(package=PACKAGE, executable='robot_node', name=f'{action}_{r}', output='screen',
                            additional_env=cascade(), parameters=[{
                                'action_name': action, 'prefix': f'/{r}', 'specialized_arguments': [f'robot_{r}'],
                                'speed': C.SPEED, 'use_sim_time': True, **params}]))
    return out


def build(context):
    run = LaunchConfiguration('dir').perform(context)
    world = json.load(open(os.path.join(run, 'world.json')))
    formulation = world['formulation']
    assert formulation in C.FORMULATIONS, formulation

    tb3 = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')
    models = ':'.join([os.path.join(run, 'models'), tb3, os.environ.get('GAZEBO_MODEL_PATH', '')])
    plugins = ':'.join([os.path.join(get_package_prefix(PACKAGE), 'lib'), os.environ.get('GAZEBO_PLUGIN_PATH', '')])
    actions = [ExecuteProcess(
        cmd=['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so',
             os.path.join(run, 'world.sdf')],
        additional_env={'GAZEBO_MODEL_PATH': models, 'GAZEBO_PLUGIN_PATH': plugins}, output='screen')]

    actions += performers(formulation)
    actions += [Node(package=PACKAGE, executable='watch_node.py', name=f'watch_{r}', output='screen',
                     arguments=['--robot', r, '--dir', run]) for r in world['poses']]
    if world['technician']:
        actions.append(Node(package=PACKAGE, executable='technician_node.py', name='technician', output='screen',
                            arguments=['--dir', run]))

    task = ground(run, formulation)
    # a robot's branch is what it observes: a technician who has moved on unseen is not one
    solver = f'--formulation {formulation} --subjective auto'
    params = {
        'plansys2': {'ros__parameters': {'use_real_time': False}},
        'planner_client': {'ros__parameters': {'plan_solver_timeout': 120.0}},
        'domain_expert': {'ros__parameters': {'POPF': {'output_dir': run}}},
        'planner': {'ros__parameters': {
            'plan_solver_timeout': 120.0, 'plan_solver_plugins': ['ALETHEIA'],
            'ALETHEIA': {'plugin': 'plansys2/AletheiaPlanSolver',
                         'command': os.path.join(SHARE, 'tools', 'plan.py'), 'arguments': solver,
                         'output_dir': run, 'task_file': task,
                         'action_mapping': os.path.join(SHARE, 'pddl', 'cleared-zone-mapping.json'),
                         'conditional_plan': 'policy'}}},
        'executor': {'ros__parameters': {'bt_builder_plugin': 'EpistemicBTBuilder',
                                         'bt_node_plugins': ['libplansys2_epistemic_bt_nodes.so']}},
        # the two robots of the checklist drive side by side
        'epistemic_bt_builder': {'ros__parameters': {'parallel_dispatch': True}},
        # a leg multiplies the worlds by its events, most of them alike: the state is kept contracted
        'epistemic_state': {'ros__parameters': {'task_file': task, 'subjective_branching': 'auto', 'contract_state': True}}}
    filled = os.path.join(run, 'params.yaml')
    open(filled, 'w').write(yaml.safe_dump(params, sort_keys=False))
    bringup = os.path.join(get_package_share_directory('plansys2_bringup'), 'launch',
                           'plansys2_bringup_launch_monolithic.py')
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup),
        launch_arguments={'model_file': os.path.join(SHARE, 'pddl', 'cleared-zone-vocabulary.pddl'),
                          'params_file': filled, 'epistemic_state': 'True',
                          'epistemic_perception': 'False'}.items()))
    mission = Node(package=PACKAGE, executable='mission.py', name='cleared_zone_mission', output='screen',
                   arguments=['--dir', run])
    recorder = Node(package=PACKAGE, executable='recorder.py', name='cleared_zone_recorder', output='screen',
                    arguments=['--dir', run])
    done = RegisterEventHandler(OnProcessExit(
        target_action=mission, on_exit=lambda e, c: [EmitEvent(event=Shutdown(reason='mission over'))]))
    return actions + [recorder, mission, done]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dir'),
        OpaqueFunction(function=build),
    ])
