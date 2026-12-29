"""Start MoveIt's planning service for the Panda arm and run the race once."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(file_path="config/panda.urdf.xacro")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    config = moveit.to_dict()
    # Name the four planners explicitly so the comparison does not depend on the package's defaults.
    planners = ["RRTConnect", "RRTstar", "PRM", "BKPIECE"]
    config["ompl"]["planner_configs"] = {name: {"type": f"geometric::{name}"} for name in planners}
    config["ompl"]["panda_arm"] = {
        "planner_configs": planners,
        "longest_valid_segment_fraction": 0.005,
        # BKPIECE will not start without one.
        "projection_evaluator": "joints(panda_joint1,panda_joint2)",
    }
    move_group = Node(package="moveit_ros_move_group", executable="move_group", parameters=[config])
    race = Node(
        package="motion_bench",
        executable="race",
        output="screen",
        parameters=[config, {"problems": LaunchConfiguration("problems"), "out": LaunchConfiguration("out")}],
    )
    stop = RegisterEventHandler(OnProcessExit(target_action=race, on_exit=[EmitEvent(event=Shutdown())]))
    return LaunchDescription(
        [DeclareLaunchArgument("problems"), DeclareLaunchArgument("out"), move_group, race, stop]
    )
