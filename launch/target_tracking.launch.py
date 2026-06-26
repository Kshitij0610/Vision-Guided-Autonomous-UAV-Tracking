import os
from ament_index_python.packages import get_package_share_directory
import launch
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('target_tracking_sim')
    world_path = os.path.join(pkg_share, 'worlds', 'target_tracking.world')
    plugins_path = os.path.join(os.environ['HOME'], 'ros2_ws/src/target_tracking_sim/plugins')

    # Add GAZEBO_PLUGIN_PATH
    set_plugin_path = launch.actions.SetEnvironmentVariable(
        name='GAZEBO_PLUGIN_PATH',
        value=[launch.substitutions.EnvironmentVariable('GAZEBO_PLUGIN_PATH', default_value=''), ':', plugins_path]
    )

    # Gazebo classic server
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world_path}.items()
    )

    # Gazebo classic client
    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gzclient.launch.py')
        )
    )

    # MAVROS Node
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        output='screen',
        parameters=[
            {'fcu_url': 'udp://127.0.0.1:14555@127.0.0.1:14550'},
            {'target_system_id': 1},
            {'target_component_id': 1},
        ]
    )

    # Gimbal Controller Node (MAVROS)
    gimbal_controller_node = Node(
        package='target_tracking_sim',
        executable='test_gimbal',
        output='screen'
    )

    # Tracking Pipeline Node (Replaces rqt_image_view)
    tracker_pipeline_node = Node(
        package='target_tracking_sim',
        executable='tracker_pipeline',
        output='screen'
    )

    person_mover_node = Node(
        package='target_tracking_sim',
        executable='person_mover',
        name='person_mover',
        output='screen'
    )

    return LaunchDescription([
        set_plugin_path,
        gzserver_cmd,
        gzclient_cmd,
        mavros_node,
        # gimbal_controller_node,
        person_mover_node,
        tracker_pipeline_node
    ])
