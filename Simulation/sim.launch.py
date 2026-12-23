# [cheesecake] ros2 launch ./sim.launch.py [gui:=false] [world:=path]
import os
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown,
                            SetEnvironmentVariable, TimerAction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = {'use_sim_time': True}


def setup(context):
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    world = os.path.abspath(LaunchConfiguration('world').perform(context))
    cmd = ['gz', 'sim', '-r'] + ([] if gui else ['-s', '--headless-rendering']) + [world]
    actions = [
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[SIM, {'config_file': os.path.join(HERE, 'model', 'bridge.yaml')}]),
    ]
    # [cheesecake] base_link -> sensor frames, same poses as model.sdf
    for child, xyz in (('base_laser', ('0.045', '0', '0.10385')), ('imu_link', ('0', '0', '0'))):
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher', parameters=[SIM],
                            arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                                       '--frame-id', 'base_link', '--child-frame-id', child]))
    if os.path.isfile(os.path.join(HERE, 'balance.py')):
        actions.append(ExecuteProcess(cmd=['python3', 'balance.py', '--ros-args', '-p', 'use_sim_time:=true'],
                                      cwd=HERE, output='screen'))
    # [cheesecake] gz starts last so the controller is up before the robot can fall
    actions.append(TimerAction(period=2.0, actions=[ExecuteProcess(cmd=cmd, output='screen', on_exit=Shutdown())]))
    return actions


def generate_launch_description():
    path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value=os.path.join(HERE, 'worlds', 'house.sdf')),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', HERE + (os.pathsep + path if path else '')),
        OpaqueFunction(function=setup),
    ])
