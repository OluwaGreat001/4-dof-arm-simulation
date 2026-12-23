import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParameter

SIM_DIR = '/root/4_DOF_ARM_SIMULATION'


def generate_launch_description():
    pkg_desc_share = get_package_share_directory('4_dof_arm_description')
    pkg_moveit_share = get_package_share_directory('4_dof_arm_moveit_config')

    # Parent directory containing 4_dof_arm_description for model:// mesh resolution
    model_path = os.path.dirname(pkg_desc_share)
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    full_model_path = f"{existing_model_path}:{model_path}" if existing_model_path else model_path

    # 1. Start Gazebo with the arm and ros2_control controllers
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_desc_share, 'launch', 'gazebo.launch.py')
        )
    )

    # 2. Spawn hand_controller once controller_manager is up
    spawn_hand_controller = TimerAction(
        period=4.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'run', 'controller_manager', 'spawner',
                    'hand_controller', '--controller-manager', '/controller_manager',
                ],
                output='screen',
            )
        ],
    )

    # 3. Start MoveIt 2 (move_group) after Gazebo finishes spawning and loading controllers
    move_group_launch = TimerAction(
        period=8.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_moveit_share, 'launch', 'move_group.launch.py')
                )
            )
        ],
    )

    # 4. Start RViz2 after move_group is up
    rviz_launch = TimerAction(
        period=14.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_moveit_share, 'launch', 'moveit_rviz.launch.py')
                )
            )
        ],
    )

    # 5. Readiness-gated MoveIt + Gazebo scene setup
    setup_scenes = TimerAction(
        period=18.0,
        actions=[
            ExecuteProcess(
                cmd=[os.path.join(SIM_DIR, 'bringup_scenes.sh')],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', full_model_path),
        SetParameter(name='use_sim_time', value=True),
        gazebo_launch,
        spawn_hand_controller,
        move_group_launch,
        rviz_launch,
        setup_scenes,
    ])
