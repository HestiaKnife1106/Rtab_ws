import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    controller_yaml = os.path.join(get_package_share_directory(
        'path_planner_server'), 'config', 'controller.yaml')
    default_bt_xml_path = os.path.join(get_package_share_directory(
        'path_planner_server'), 'config', 'behavior.xml')
    planner_yaml = os.path.join(get_package_share_directory(
        'path_planner_server'), 'config', 'planner_server.yaml')
    recovery_yaml = os.path.join(get_package_share_directory(
        'path_planner_server'), 'config', 'recovery.yaml')
    bt_navigator_yaml = os.path.join(get_package_share_directory(
        'path_planner_server'), 'config', 'bt_navigator.yaml')
    nav2_yaml = os.path.join(get_package_share_directory(
        'localization_server'), 'config', 'amcl_config.yaml')
    waypoint_follower_yaml = os.path.join(get_package_share_directory(
        'path_planner_server'), 'config', 'waypoint_follower.yaml')
    rviz_config_file_path = os.path.join(get_package_share_directory(
        'path_planner_server'), 'rviz_config', 'pathplanning.rviz')
    velocity_smoother_yaml = os.path.join(get_package_share_directory(
        'path_planner_server'), 'config', 'velocity_smoother.yaml')
    smoother_server_yaml = os.path.join(get_package_share_directory(
        'path_planner_server'), 'config', 'smoother_server.yaml')
    collision_monitor_yaml = os.path.join(get_package_share_directory(
        'path_planner_server'), 'config', 'collision_monitor.yaml')
    remappings = [('/tf', 'tf'),
                  ('/tf_static', 'tf_static')]
    aruco_params = os.path.join(
        get_package_share_directory('ros2_aruco'),
        'config',
        'aruco_parameters.yaml'
        )
    return LaunchDescription([
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': '/home/robotic/vlmaps_ws/debug_obstacle_map.yaml'}]
            #/home/robotics/rtab_ws/rtabmap_15_50_M10_single_edited/rtabmap_15_50_M10_single_edited.yaml
        ),

        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[nav2_yaml]
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[controller_yaml]),

        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[planner_yaml]),

        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[recovery_yaml]),

        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[bt_navigator_yaml, {'default_bt_xml_filename': default_bt_xml_path}]),

        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            name='rviz2_node',
            arguments=['-d', rviz_config_file_path]),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[waypoint_follower_yaml]),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[velocity_smoother_yaml],
            remappings=remappings +[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[smoother_server_yaml],
            remappings=remappings),
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[collision_monitor_yaml],
            remappings=remappings),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{'autostart': True},
                        {'node_names': ['map_server',
                                        'amcl',
                                        'controller_server',
                                        'planner_server',
                                        'behavior_server',
                                        'bt_navigator',
                                        'waypoint_follower',
                                        'smoother_server',
                                        'velocity_smoother',
                                        'collision_monitor']}]),
        
        Node(
            package='ros2_aruco',
            executable='aruco_node',
            parameters=[aruco_params]),

        Node(
            package='goto_aruco',
            executable='goto_aruco_action_server',
            #name='goto_aruco_action_server',
            output='screen'),

        Node(
            package='my_marker_pkg', # 換成你實際放置該 script 的 package 名稱
            executable='marker_pub', # 換成你在 setup.py 設定的 console_script 名稱
            name='marker_publisher',
            output='screen'
        ),
        Node(
            package='navigatethroughposes', 
            executable='snapshot_server', 
            name='sbapshot_server',
            output='screen'
        ),
    ])
