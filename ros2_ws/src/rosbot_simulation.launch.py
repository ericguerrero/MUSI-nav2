#!/usr/bin/env python3
"""
MUSI-nav2 ROSbot 2R simulation.

Starts Gazebo Fortress with the Husarion ROSbot 2R: drive controller, EKF,
LiDAR and IMU, the same stack and topics as the lab robot. This file only
chooses the world and translates arguments; the robot itself comes from
rosbot_gazebo, pinned to the commit the robot's driver was built from.

Usage:
    ros2 launch /ros2_ws/src/rosbot_simulation.launch.py

Optional arguments:
    world:=<name|path>   husarion_world (default), husarion_office,
                         empty_with_plugins, sonoma_raceway, park_bay (this
                         repository's, in /shared/worlds), or an absolute path
                         to an .sdf file
    headless:=true       no Gazebo window, saves CPU
    x:= y:= yaw:=0.0     spawn pose; x and y default to the world's
                         default_spawn in /shared/configs/worlds.yaml, else
                         0.0 and -2.0
    mecanum:=true        mecanum wheels and mecanum_drive_controller

The simulated camera is off. Set ROSBOT_CAMERA=true before launching to add it.

Topics: /cmd_vel in; /odometry/filtered, /scan, /imu_broadcaster/imu,
/joint_states, /tf out.
"""

import os
import re
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

DEFAULT_WORLD = "husarion_world"
# Worlds of this repository; husarion_gz_worlds is part of the image and cannot
# take them.
LOCAL_WORLDS_DIR = "/shared/worlds"
# Spawn pose and start camera per world, shared with simulation.launch.py.
WORLDS_CONFIG = "/shared/configs/worlds.yaml"
# Husarion's spawn when the world names none.
DEFAULT_SPAWN = ("0.0", "-2.0")
# Husarion's gz_sim.launch.py always passes this GUI configuration, and a
# --gui-config overrides any camera the world's SDF sets.
HUSARION_GUI_CONFIG = ("husarion_gz_worlds", "config", "teleop.config")


class WorldNotFoundError(ValueError):
    """The requested world is neither a known name nor an existing .sdf file."""


class InvalidFlagError(ValueError):
    """A boolean launch argument was neither true nor false."""


def _world_names(directory):
    if not os.path.isdir(directory):
        return []
    return [f[: -len(".sdf")] for f in os.listdir(directory) if f.endswith(".sdf")]


def resolve_world(world, worlds_dir, local_dir=LOCAL_WORLDS_DIR):
    """Return the .sdf path for a world name in worlds_dir or local_dir, or an
    absolute path. A name in both resolves to the one in worlds_dir."""
    if os.path.isabs(world):
        if os.path.isfile(world):
            return world
        raise WorldNotFoundError(f"World file not found: {world}")
    for directory in (worlds_dir, local_dir):
        path = os.path.join(directory, f"{world}.sdf")
        if os.path.isfile(path):
            return path
    available = sorted(set(_world_names(worlds_dir) + _world_names(local_dir)))
    raise WorldNotFoundError(
        f"Unknown world '{world}'. Available: {', '.join(available)}, or an absolute .sdf path"
    )


def world_entry(world, config_path=WORLDS_CONFIG):
    """The world's entry in worlds.yaml, or {} for a world it does not name.
    Worlds only Gazebo Fortress loads sit under fortress_worlds, so that
    simulation.launch.py does not offer them."""
    if os.path.isabs(world) or not os.path.isfile(config_path):
        return {}
    with open(config_path) as f:
        config = yaml.safe_load(f) or {}
    for section in ("worlds", "fortress_worlds"):
        entry = (config.get(section) or {}).get(world)
        if entry:
            return entry
    return {}


def spawn_pose(x, y, entry, default=DEFAULT_SPAWN):
    """Spawn x and y as strings: the given ones, else the world's, else default."""
    spawn = entry.get("default_spawn") or {}
    return (
        x or str(spawn.get("x", default[0])),
        y or str(spawn.get("y", default[1])),
    )


def spawn_height(entry):
    """Spawn z as a string: the world's, else 0.0 for a ground plane at z = 0."""
    return str((entry.get("default_spawn") or {}).get("z", "0.0"))


def gui_config_with_camera(text, pose):
    """The GUI configuration text with its start camera set to pose."""
    out, count = re.subn(r"<camera_pose>[^<]*</camera_pose>",
                         f"<camera_pose>{pose}</camera_pose>", text)
    if count == 0:
        raise ValueError("The GUI configuration has no camera_pose to set.")
    return out


def world_gui_config(pose):
    """Write Husarion's GUI configuration with the world's camera; return its path."""
    package, *rest = HUSARION_GUI_CONFIG
    with open(os.path.join(get_package_share_directory(package), *rest)) as f:
        text = gui_config_with_camera(f.read(), pose)
    with tempfile.NamedTemporaryFile("w", suffix=".config", prefix="rosbot_gui_",
                                     delete=False) as f:
        f.write(text)
    return f.name


def gz_flag(value):
    """Husarion's launch files accept only 'True' and 'False' for booleans."""
    lowered = value.strip().lower()
    if lowered not in ("true", "false"):
        raise InvalidFlagError(f"Expected true or false, got '{value}'")
    return "True" if lowered == "true" else "False"


def include_rosbot_simulation(context):
    """Resolve arguments at launch time and include rosbot_gazebo's launch file."""
    worlds_dir = os.path.join(get_package_share_directory("husarion_gz_worlds"), "worlds")

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    simulation_launch = os.path.join(
        get_package_share_directory("rosbot_gazebo"), "launch", "simulation.launch.py"
    )
    entry = world_entry(arg("world"))
    x, y = spawn_pose(arg("x"), arg("y"), entry)
    launch_arguments = {
        "gz_world": resolve_world(arg("world"), worlds_dir),
        "gz_headless_mode": gz_flag(arg("headless")),
        "mecanum": gz_flag(arg("mecanum")),
        "x": x,
        "y": y,
        "z": spawn_height(entry),
        "yaw": arg("yaw"),
    }
    if entry.get("camera") and gz_flag(arg("headless")) == "False":
        # Reaches Husarion's gz_sim.launch.py, which reads gz_gui from the context.
        launch_arguments["gz_gui"] = world_gui_config(entry["camera"])
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(simulation_launch),
            launch_arguments=launch_arguments.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value=DEFAULT_WORLD,
                                  description="World name in husarion_gz_worlds or /shared/worlds, or an absolute .sdf path"),
            DeclareLaunchArgument("headless", default_value="false",
                                  description="Run Gazebo without its window"),
            DeclareLaunchArgument("mecanum", default_value="false",
                                  description="Use mecanum wheels and mecanum_drive_controller"),
            DeclareLaunchArgument("x", default_value="",
                                  description="Spawn x in metres; empty: the world's, else 0.0"),
            DeclareLaunchArgument("y", default_value="",
                                  description="Spawn y in metres; empty: the world's, else -2.0"),
            DeclareLaunchArgument("yaw", default_value="0.0", description="Spawn yaw in radians"),
            OpaqueFunction(function=include_rosbot_simulation),
        ]
    )
