"""
aruco_tracker.launch.py
================================================================================
역할:
    amr_aruco_tracker_node를 로봇 네임스페이스(robot4 / robot5)와 함께
    간편하게 실행하는 ROS 2 Launch 파일입니다.

실행 예시:
    # 기본값(robot4) 실행
    ros2 launch amr_aruco_tracker aruco_tracker.launch.py

    # 5번 로봇용 실행
    ros2 launch amr_aruco_tracker aruco_tracker.launch.py robot_ns:=robot5
================================================================================
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """robot_ns launch 인자를 받아 해당 네임스페이스로 amr_aruco_tracker_node를 실행합니다."""
    # 실행 시 robot_ns:=robot4 또는 robot_ns:=robot5 로 지정할 수 있는 인자 선언
    robot_ns_arg = DeclareLaunchArgument(
        'robot_ns',
        default_value='robot4',
        description='대상 로봇 네임스페이스 (예: robot4, robot5)',
    )

    robot_ns = LaunchConfiguration('robot_ns')

    # ROS 2 표준 namespace를 노드에 부여합니다.
    # (노드 내부 self.get_namespace()가 /robot4 또는 /robot5로 읽힙니다.)
    aruco_tracker_node = Node(
        package='amr_aruco_tracker',
        executable='amr_aruco_tracker_node',
        name='amr_aruco_tracker_node',
        namespace=robot_ns,
        output='screen',
        parameters=[{'robot_ns': robot_ns}],
    )

    return LaunchDescription([
        robot_ns_arg,
        aruco_tracker_node,
    ])
