from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

from pathlib import Path


def generate_launch_description():

    workspace = "/root/robot_ws"

    urdf_path = (
        Path(workspace)
        / "src/URDF_Robot_Guide/urdf/guide_colored.urdf"
    )

    robot_description = urdf_path.read_text()

    # Arduino communication and odometry
    arduino = ExecuteProcess(
        cmd=[
            "python3",
            workspace + "/hardware/serial_bridge.py"
        ],
        output="screen"
    )

    # LD06 LiDAR
    lidar = ExecuteProcess(
        cmd=[
            "ros2", "launch",
            "ldlidar_stl_ros2", "ld06.launch.py"
        ],
        output="screen"
    )

    # Robot model
    robot_state = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": False
        }],
        output="screen"
    )

    # LiDAR orientation correction
    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--x", "0",
            "--y", "0",
            "--z", "0",
            "--roll", "0",
            "--pitch", "0",
            "--yaw", "1.5707963",
            "--frame-id", "Lidar_Link",
            "--child-frame-id", "laser_link"
        ],
        output="screen"
    )

    # Scan synchronization
    scan_sync = ExecuteProcess(
        cmd=[
            "python3",
            workspace + "/hardware/scan_sync.py"
        ],
        output="screen"
    )

    # SLAM Toolbox
    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        parameters=[{
            "use_sim_time": False,
            "base_frame": "base_link",
            "odom_frame": "odom",
            "map_frame": "map",
            "scan_topic": "/scan_sync",
            "mode": "mapping",
            "minimum_travel_distance": 0.05,
            "minimum_travel_heading": 0.05
        }],
        output="screen"
    )

    # RViz
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        parameters=[{
            "use_sim_time": False
        }],
        output="screen"
    )

    return LaunchDescription([
        arduino,
        lidar,
        robot_state,
        lidar_tf,

        TimerAction(
            period=4.0,
            actions=[scan_sync]
        ),

        TimerAction(
            period=7.0,
            actions=[slam]
        ),

        TimerAction(
            period=10.0,
            actions=[rviz]
        )
    ])

