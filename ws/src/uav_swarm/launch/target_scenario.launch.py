"""Launch an FSS-driven target scenario.

Pipeline (Python → launch-time, C++ → runtime):

  1. Read the scenario YAML
  2. For each drone: pick a random spawn + generate role-shaped waypoints
     via the pure-Python PathGenerator
  3. Include the existing FSS + bridge launches (spawn N PX4 drones, start
     pose_bridge per drone)
  4. Launch one C++ target_mover per drone in that drone's namespace,
     passing the pre-computed waypoint arrays as parameters

Arming and OFFBOARD can be driven by the keyboard interface (same as
teammate's workflow) or by target_mover's auto_arm_delay_sec parameter.
"""

import os
import random
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from uav_swarm.behavior_profiles import get_profile
from uav_swarm.path_generator import PathGenerator
from uav_swarm.scenario_config import ScenarioConfig


def _default_config_path() -> str:
    return os.path.join(
        get_package_share_directory('uav_swarm'),
        'config', 'target_scenario_default.yaml')


def make_target_movers(context):
    """OpaqueFunction: read YAML, compute waypoints, spawn one C++ mover per drone."""
    config_path = LaunchConfiguration('config').perform(context)
    auto_arm_delay = float(LaunchConfiguration('auto_arm_delay_sec').perform(context))

    scenario = ScenarioConfig.load_from_yaml(config_path)
    target = scenario.target.as_tuple()
    bmin = scenario.spawn_region.min.as_tuple()
    bmax = scenario.spawn_region.max.as_tuple()

    base_seed = scenario.random_seed
    nodes = []

    for i, spec in enumerate(scenario.drones):
        rng = random.Random((base_seed + i) if base_seed is not None else None)
        spawn = PathGenerator.random_spawn(
            bmin, bmax, spec.altitude.min, spec.altitude.max, rng)
        waypoints = PathGenerator.generate(
            spawn, target, get_profile(spec.role), spec, rng)

        xs = [float(wp[0]) for wp in waypoints]
        ys = [float(wp[1]) for wp in waypoints]
        zs = [float(wp[2]) for wp in waypoints]

        nodes.append(Node(
            package='uav_swarm',
            executable='target_mover',
            namespace=spec.drone_id,
            name='target_mover',
            output='screen',
            parameters=[{
                'drone_id': spec.drone_id,
                'role': spec.role,
                'on_finish': spec.on_finish,
                'tick_rate_hz': scenario.sim_tick_rate,
                'waypoint_tolerance': scenario.waypoint_tolerance,
                'auto_arm_delay_sec': auto_arm_delay,
                'waypoints_x': xs,
                'waypoints_y': ys,
                'waypoints_z': zs,
            }],
        ))
    return nodes


def _num_drones_from_config(context):
    """FSS must spawn as many drones as the YAML lists."""
    scenario = ScenarioConfig.load_from_yaml(
        LaunchConfiguration('config').perform(context))
    return str(len(scenario.drones))


def make_marker_actions(context):
    """Spawn a bright marker above each drone, driven by a second pose_bridge.

    Markers are a separate Gazebo model (target_marker) whose pose is set by
    an extra pose_bridge instance per drone using a z_offset. Reuses the
    existing pose_bridge executable with different parameters — no new code.
    Entirely skipped when enable_markers is false.
    """
    scenario = ScenarioConfig.load_from_yaml(
        LaunchConfiguration('config').perform(context))
    world = LaunchConfiguration('world_name').perform(context)
    rate = LaunchConfiguration('update_rate').perform(context)
    marker_offset = float(LaunchConfiguration('marker_z_offset').perform(context))

    models_dir = os.path.join(
        get_package_share_directory('arpo_description'), 'models')
    marker_sdf = os.path.join(models_dir, 'target_marker', 'model.sdf')

    actions = []
    for i, _spec in enumerate(scenario.drones, start=1):
        marker_name = f'marker_uav{i}'
        # Spawn a target_marker entity named marker_uavN. Pose is overwritten
        # the moment the first pose arrives, so the initial pose is a throwaway.
        actions.append(ExecuteProcess(
            cmd=['gz', 'service', '-s', f'/world/{world}/create',
                 '--reqtype', 'gz.msgs.EntityFactory',
                 '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '5000',
                 '--req', f'sdf_filename: "{marker_sdf}", name: "{marker_name}", '
                          'pose: {position: {x: 0, y: 0, z: -100}}'],
            output='log',
        ))
        # Launch a pose_bridge per marker, offset above the drone it tracks.
        actions.append(Node(
            package='arpo_gz_bridge',
            executable='pose_bridge',
            namespace=f'uav{i}',
            name='marker_bridge',
            output='log',
            parameters=[{
                'model_name': marker_name,
                'world_name': world,
                'update_rate_hz': float(rate),
                'ros_topic': 'mavros/local_position/pose',
                'z_offset': marker_offset,
            }],
        ))
    return actions


def make_included_launches(context):
    num_drones = _num_drones_from_config(context)
    world = LaunchConfiguration('world_name').perform(context)
    rate = LaunchConfiguration('update_rate').perform(context)
    z_off = LaunchConfiguration('z_offset').perform(context)
    fss_batch_size = LaunchConfiguration('fss_batch_size').perform(context)
    fss_batch_delay_ms = LaunchConfiguration('fss_batch_delay_ms').perform(context)
    fss_enable_rviz = LaunchConfiguration('fss_enable_rviz').perform(context)

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('fss_px4_sim'), 'launch',
                'px4_rotor_sim_multi.launch.py'])),
            launch_arguments={
                'num_drones': num_drones,
                # Stagger PX4 startup so large scenarios don't starve late drones.
                # FSS default is 0 (all at once) which only works for ~10 drones.
                'startup_batch_size': fss_batch_size,
                'startup_batch_delay_ms': fss_batch_delay_ms,
                # RViz for 30+ drones is heavy; Gazebo is enough for sensor work.
                'enable_rviz': fss_enable_rviz,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('arpo_bringup'), 'launch', 'sim.launch.py'])),
            launch_arguments={
                'num_uavs': num_drones,
                'world_name': world,
                'update_rate': rate,
                'z_offset': z_off,
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_COLORIZED_OUTPUT', '1'),

        DeclareLaunchArgument(
            'config', default_value=_default_config_path(),
            description='Path to the scenario YAML.'),
        DeclareLaunchArgument(
            'world_name', default_value='arpo',
            description='Gazebo world name (must match arpo_world.sdf).'),
        DeclareLaunchArgument(
            'update_rate', default_value='20.0',
            description='Pose bridge update rate (Hz).'),
        DeclareLaunchArgument(
            'z_offset', default_value='0.1',
            description='Per-drone Z offset passed to pose_bridge.'),
        DeclareLaunchArgument(
            'auto_arm_delay_sec', default_value='0.0',
            description='If > 0, target_mover auto-arms + OFFBOARDs after N seconds '
                        '(0 = require manual arm via keyboard interface).'),
        DeclareLaunchArgument(
            'fss_batch_size', default_value='10',
            description='PX4 drones per startup batch (FSS startup_batch_size).'),
        DeclareLaunchArgument(
            'fss_batch_delay_ms', default_value='2000',
            description='Delay between FSS startup batches in ms. Needed for '
                        'num_drones > ~10; FSS default (0) starves late drones.'),
        DeclareLaunchArgument(
            'fss_enable_rviz', default_value='false',
            choices=['true', 'false'],
            description='Start FSS RViz. Default off for target scenarios (Gazebo suffices).'),
        DeclareLaunchArgument(
            'enable_markers', default_value='true',
            choices=['true', 'false'],
            description='Spawn a bright emissive sphere above each drone for '
                        'visibility. Toggle off for cleaner sensor data runs.'),
        DeclareLaunchArgument(
            'marker_z_offset', default_value='2.0',
            description='Vertical offset (metres, ENU up) of marker above its drone.'),
        DeclareLaunchArgument(
            'keyboard_in_xterm', default_value='false',
            choices=['true', 'false'],
            description='Open the keyboard interface in its own xterm.'),

        OpaqueFunction(function=make_included_launches),

        # Optional keyboard override (same pattern as auto_drone.launch.py)
        Node(
            package='uav_swarm',
            executable='swarm_keyboard_interface',
            name='keyboard_interface',
            namespace='uav_swarm',
            prefix='xterm -e',
            output='screen',
            parameters=[{'num_uavs': 5}],
            condition=IfCondition(LaunchConfiguration('keyboard_in_xterm')),
        ),

        OpaqueFunction(function=make_target_movers),

        # Visibility markers — one bright sphere above each drone,
        # driven by an extra pose_bridge with z_offset.
        OpaqueFunction(
            function=make_marker_actions,
            condition=IfCondition(LaunchConfiguration('enable_markers')),
        ),
    ])
