from launch import LaunchDescription
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("4_dof_arm", package_name="4_dof_arm_moveit_config")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )
    return LaunchDescription([
        SetParameter(name="use_sim_time", value=True),
        SetParameter(name="trajectory_execution.allowed_start_tolerance", value=1.5),
        generate_move_group_launch(moveit_config),
    ])
