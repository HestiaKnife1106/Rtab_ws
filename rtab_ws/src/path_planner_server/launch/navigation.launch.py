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
        'path_planner_server'), 'config', 'amcl_config.yaml')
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
    return LaunchDescription([
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': '/home/robotics/Downloads/rtab_ws_test/rtab_ws/RTABMAP/rtabmap.yaml'}]
            # parameters=[{'yaml_filename': '/home/robotic/vlmaps_ws/temp/rtabmap.yaml'}]
            #/home/robotics/rtab_ws/rtabmap_15_50_M10_single_edited/rtabmap_15_50_M10_single_edited.yaml
        ),

        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[nav2_yaml]
        ),
        # Node(
        #     package='nav2_controller',
        #     executable='controller_server',
        #     name='controller_server',
        #     output='screen',
        #     parameters=[controller_yaml]),

        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[controller_yaml],
            remappings=remappings + [
                ('cmd_vel', 'cmd_vel_nav')
            ]
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[planner_yaml]),

        # Node(
        #     package='nav2_behaviors',
        #     executable='behavior_server',
        #     name='behavior_server',
        #     output='screen',
        #     parameters=[recovery_yaml]),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[recovery_yaml],
            remappings=remappings + [
                ('cmd_vel', 'cmd_vel_nav')
            ]
        ),

        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            # 注意：'default_bt_xml_filename' 是 Humble 的名稱，Jazzy 不認，所以 behavior.xml 目前沒有被用到，
            # 實際跑的是 Nav2 預設的 BT。behavior.xml 是 NavigateThroughPoses 用的，而且用了 error_msg、
            # input/output_waypoint_statuses 這些 Jazzy 1.3.13 不支援的 port，直接改成
            # 'default_nav_through_poses_bt_xml' 會讓 BT 載入失敗。要啟用的話得先拿掉那些 port。
            parameters=[bt_navigator_yaml, {
                'default_bt_xml_filename': default_bt_xml_path}]),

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
        # Node(
        #     package='nav2_velocity_smoother',
        #     executable='velocity_smoother',
        #     name='velocity_smoother',
        #     output='screen',
        #     parameters=[velocity_smoother_yaml],
        #     remappings=remappings +[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[velocity_smoother_yaml],
            remappings=remappings + [
                ('cmd_vel', 'cmd_vel_nav'),
                # 原本輸出到 cmd_vel_smoothed 再經過 min_wz_filter；min_wz_filter 已拿掉，直接接到 collision_monitor 的輸入
                ('cmd_vel_smoothed', 'cmd_vel_filtered')
            ]
        ),
        # min_wz_filter 已停用（原本是替 MPPI 補太小的速度）。換成 RPP 後不需要，而且它會：
        #   1. 把原地旋轉的小角速度一律補成 0.6 rad/s，RotationShim 減速不了，停下時多轉約 15°
        #   2. 0.5 秒沒收到指令就往 cmd_vel_filtered 發 0，跟 path.py 的 rotate_to_yaw 打架
        # 要恢復的話，把下面這段取消註解，並把上面 velocity_smoother 的輸出改回 'cmd_vel_smoothed'。
        # Node(
        #     package='path_planner_server',
        #     executable='min_wz_filter',
        #     name='min_wz_filter',
        #     output='screen',
        #     parameters=[{
        #         'min_wz': 0.6,
        #         'trigger_wz': 0.001,
        #         'low_vx_threshold': 0.025,
        #         'turn_in_place_threshold': 0.2,
        #         'turn_in_place_release': 0.1,
        #         'command_timeout': 0.5,
        #         'min_vx': 0.03,       # Tracer 起步門檻約 0.02 m/s，低於此值的命令拉到 0.03
        #         'vx_trigger': 0.001   # |vx| 小於此值視為停止，不補償
        #     }],
        #     remappings=[
        #         ('cmd_vel_in', 'cmd_vel_smoothed'),
        #         ('cmd_vel_out', 'cmd_vel_filtered')
        #     ]
        # ),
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

    ])
