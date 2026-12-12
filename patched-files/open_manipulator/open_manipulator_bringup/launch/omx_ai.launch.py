#!/usr/bin/env python3
#
# Copyright 2024 ROBOTIS CO., LTD.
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
#
# Author: Sungho Woo, Woojin Wie, Junha Cha

"""Launch file for AI teleoperation of OMX L for leader, OMX F for follower."""

import grp
import os
import pwd
import shlex
import shutil
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import TimerAction
from launch.event_handlers import OnProcessExit
from launch.event_handlers import OnProcessStart
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def start_teleoperation(context):
    """Check both serial ports before starting any robot processes."""
    follower_port = LaunchConfiguration('follower_port').perform(context)
    leader_port = LaunchConfiguration('leader_port').perform(context)
    use_leader = LaunchConfiguration('start_leader').perform(context).lower() == 'true'
    ports = (follower_port, leader_port) if use_leader else (follower_port,)
    for port in ports:
        if not os.path.exists(port):
            raise RuntimeError(f'OMX serial port not found: {port}')

    group_command = None
    if not all(os.access(port, os.R_OK | os.W_OK) for port in ports):
        user = pwd.getpwuid(os.getuid())
        group_command = shutil.which('sg')
        dialout = grp.getgrnam('dialout').gr_gid
        if group_command is None or dialout not in os.getgrouplist(user.pw_name, user.pw_gid):
            raise RuntimeError(f'OMX serial ports require dialout access for {user.pw_name}.')

        check = ' && '.join(
            f'test -r {shlex.quote(port)} && test -w {shlex.quote(port)}' for port in ports
        )
        result = subprocess.run(
            [group_command, 'dialout', '-c', check],
            stdin=subprocess.DEVNULL,
            timeout=5,
            check=False,
        )
        if result.returncode:
            raise RuntimeError('OMX serial ports are inaccessible through dialout.')

    def robot_process(launch_file, port, *launch_args):
        command = [
            'ros2', 'launch', 'open_manipulator_bringup', launch_file, f'port_name:={port}',
            *launch_args,
        ]
        if group_command:
            # The setuid sg executable strips LD_LIBRARY_PATH from its environment.
            library_path = shlex.quote(os.environ.get('LD_LIBRARY_PATH', ''))
            shell_command = f'export LD_LIBRARY_PATH={library_path}; exec {shlex.join(command)}'
            command = [group_command, 'dialout', '-c', shell_command]
        return ExecuteProcess(cmd=command, output='screen')

    # The parent launch owns homing, so the follower must not start a second executor.
    start_follower = robot_process('omx_f_follower_ai.launch.py', follower_port, 'init_position:=false')

    # Step 2: Run the joint trajectory executor for the follower
    raised_home = LaunchConfiguration('raised_test_home').perform(context).lower() == 'true'
    home_file = 'initial_positions.yaml'
    if not use_leader:
        home_file = 'pingpong_act_initial_positions.yaml'
    elif raised_home:
        home_file = 'raised_initial_positions.yaml'
    trajectory_params_file = PathJoinSubstitution([
        FindPackageShare('open_manipulator_bringup'),
        'config',
        'omx_f_follower_ai',
        home_file,
    ])

    joint_trajectory_executor = Node(
        package='open_manipulator_bringup',
        executable='joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )

    if use_leader:
        start_leader = robot_process('omx_l_leader_ai.launch.py', leader_port)

    recording_processes = []
    manager_process = None
    if LaunchConfiguration('start_recording_tools').perform(context).lower() == 'true':
        for camera_name in ('camera1', 'camera2', 'camera3'):
            device = LaunchConfiguration(f'{camera_name}_device').perform(context)
            if device:
                capture_args = []
                if camera_name == 'camera2':
                    capture_args = [
                        f'image_{axis}:={LaunchConfiguration(f"camera2_{axis}").perform(context)}'
                        for axis in ('width', 'height')
                    ]
                camera_node = Node(
                    package='open_manipulator_bringup',
                    executable='camera_reconnect',
                    arguments=[camera_name, device, *capture_args],
                    output='screen',
                )
                if camera_name == 'camera3':
                    camera_node = TimerAction(period=4.0, actions=[camera_node])
                recording_processes.append(camera_node)
        if LaunchConfiguration('start_manager').perform(context).lower() == 'true':
            manager_command = [os.path.expanduser('~/physical_ai_tools/docker/start_omx_manager.sh')]
            if LaunchConfiguration('start_throw_panel').perform(context).lower() == 'true':
                manager_command.append('--with-throw')
            manager_process = ExecuteProcess(cmd=manager_command, output='screen')
            if use_leader:
                recording_processes.append(manager_process)

    def start_leader_after_homing(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='OMX-F homing failed.'))]
        if not use_leader:
            ready = [LogInfo(msg='OMX-F homing completed. Ready for policy inference.')]
            if manager_process is not None:
                ready.append(manager_process)
            return ready
        return [LogInfo(msg='Starting omx_l_leader_ai.launch.py...'), start_leader]

    return [
        RegisterEventHandler(
            OnProcessExit(
                target_action=start_follower,
                on_exit=[EmitEvent(event=Shutdown(reason='OMX-F bringup exited.'))],
            )
        ),
        # Step 2: Ensure joint_trajectory_executor starts after start_follower
        RegisterEventHandler(
            OnProcessStart(
                target_action=start_follower,
                on_start=[
                    LogInfo(
                        msg=(
                            '✅ omx_f_follower_ai.launch.py has fully started. '
                            'Running joint_trajectory_executor...'
                        )
                    ),
                    joint_trajectory_executor,
                ],
            )
        ),
        # Step 3: Ensure start_leader starts after joint_trajectory_executor
        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_trajectory_executor,
                on_exit=start_leader_after_homing,
            )
        ),
        LogInfo(msg='Starting omx_f_follower_ai.launch.py...'),
        start_follower,
        *recording_processes,
    ]


def generate_launch_description():
    """Generate launch description for AI teleoperation."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'start_leader', default_value='true',
            description='Start leader teleoperation after homing.',
        ),
        DeclareLaunchArgument(
            'start_recording_tools',
            default_value='true',
            description='Start the recording cameras, Physical AI server, and manager browser.',
        ),
        DeclareLaunchArgument('start_manager', default_value='true'),
        DeclareLaunchArgument(
            'raised_test_home', default_value='false',
            description='End follower homing at the first step for hardware tests.',
        ),
        DeclareLaunchArgument(
            'start_throw_panel', default_value='false',
            description='Enable the OMX throw panel alongside the inference backend.',
        ),
        DeclareLaunchArgument(
            'camera1_device', default_value='/dev/video2', description='Camera 1 video device.',
        ),
        DeclareLaunchArgument(
            'camera2_device', default_value='/dev/video4',
            description='Gripper camera video device. Empty disables camera 2.',
        ),
        DeclareLaunchArgument(
            'camera3_device', default_value='', description='Optional third preview camera device.',
        ),
        DeclareLaunchArgument('camera2_width', default_value='320'),
        DeclareLaunchArgument('camera2_height', default_value='240'),
        DeclareLaunchArgument(
            'follower_port',
            default_value=(
                '/dev/serial/by-id/'
                'usb-ROBOTIS_OpenRB-150_9F3EB2F35157375037202020FF112D0D-if00'
            ),
            description='Serial port for the OMX-F follower.',
        ),
        DeclareLaunchArgument(
            'leader_port',
            default_value=(
                '/dev/serial/by-id/'
                'usb-ROBOTIS_OpenRB-150_6DA62CE25157375037202020FF131022-if00'
            ),
            description='Serial port for the OMX-L leader.',
        ),
        OpaqueFunction(function=start_teleoperation),
    ])
