import os
import sys
from ament_index_python.packages import get_package_share_directory
sys.path.append(os.path.join(get_package_share_directory('rm_vision_bringup'), 'launch'))


def generate_launch_description():

    from common import node_params, launch_params, infantry_state_publisher
    from launch_ros.descriptions import ComposableNode
    from launch_ros.actions import ComposableNodeContainer, Node  
    from launch.actions import TimerAction, Shutdown
    from launch import LaunchDescription

    hik_detector_node = Node(
        package='armor_detector',
        executable='armor_detector_node',
        namespace='',
        output='both',
        respawn = True,
        respawn_delay=1.0,
        emulate_tty=True,
        # on_exit=Shutdown(),
        parameters=[node_params],
    )

    if (launch_params['camera'] == 'hik'):
        cam_detector = hik_detector_node
    elif (launch_params['camera'] == 'galaxy'):
        cam_detector = galaxy_detector_node

    tracker_node = Node(
        package='armor_tracker',
        executable='armor_tracker_node',
        output='both',
        respawn = True,
        respawn_delay=1.0,
        emulate_tty=True,
        # on_exit=Shutdown(),
        parameters=[node_params],
        # arguments=['--ros-args', '--log-level', 'armor_tracker:='+launch_params['tracker_log_level']],
    )

    rm_serial_driver_node = Node(
        package='rm_serial_driver',
        executable='rm_serial_driver_node',
        namespace='',
        output='both',
        respawn = True,
        respawn_delay=1.0,
        emulate_tty=True,
        # on_exit=Shutdown(),
        parameters=[node_params],
    )

    rm_angle_solver_node = Node(
        package='rm_angle_solver',
        executable='rm_angle_solver_node',
        name='rm_angle_solver',
        output='both',
        respawn = True,
        respawn_delay= 1.0,
        emulate_tty=True,
        # on_exit=Shutdown(),
        parameters=[node_params],
    )

    delay_serial_node = TimerAction(
        period=0.0,
        actions=[rm_serial_driver_node],
    )

    delay_tracker_node = TimerAction(
        period=0.2,
        actions=[tracker_node],
    )

    delay_camera_detector_node = TimerAction(
        period=0.3,
        actions=[cam_detector],
    )

    delay_rm_angle_solver_node = TimerAction(
        period=0.4,
        actions=[rm_angle_solver_node],
    )

    armor_simulation_node = Node(
        package='filter_test',
        executable='armor_simulation',
        name='armor_simulation',
        output='screen',
        parameters=[node_params],
    )

    return LaunchDescription([
    # rm_serial_driver_node,        # 串口节点

    infantry_state_publisher,       # 步兵机器人坐标系转换
    # sentry_state_publisher,       # 哨兵机器人坐标系转换

    delay_camera_detector_node,   # 自瞄识别节点
    tracker_node,                 # 自瞄追踪节点
    rm_angle_solver_node,         # 自瞄解算节点

    # armor_simulation_node,        # 模拟detector发送数据节点
    ])
