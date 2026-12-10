from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, GroupAction
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "ur5e_2f85", package_name="ur5e_moveit_config"
    ).to_moveit_configs()
    generated = generate_move_group_launch(moveit_config)
    # MoveIt Jazzy can unload the capability and controller plugins before its
    # executor releases their objects (moveit2#3680). Keep those libraries loaded
    # for the lifetime of this process only.
    preload = " ".join(str(Path(get_package_prefix(package)) / "lib" / library)
                       for package, library in (
                           ("pilz_industrial_motion_planner", "libsequence_capability.so"),
                           ("moveit_simple_controller_manager", "libmoveit_simple_controller_manager.so"),
                       ))
    return LaunchDescription([GroupAction([
        AppendEnvironmentVariable("LD_PRELOAD", preload, separator=" "),
        SetParameter(name="use_sim_time", value=True),
        *generated.entities,
    ])])
