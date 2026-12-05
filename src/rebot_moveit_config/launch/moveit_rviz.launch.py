from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_moveit_rviz_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "ReBot_Arm_DM", package_name="rebot_moveit_config"
    ).to_moveit_configs()

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument("use_sim_time", default_value="true"))
    ld.add_action(
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time"))
    )
    for entity in generate_moveit_rviz_launch(moveit_config).entities:
        ld.add_action(entity)
    return ld