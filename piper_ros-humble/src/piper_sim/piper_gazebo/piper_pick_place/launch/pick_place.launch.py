from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("piper_gazebo"),
                    "launch",
                    "piper_with_gripper",
                    "piper_gazebo.launch.py",
                ]
            )
        )
    )

    pick_place_node = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="piper_gazebo",
                executable="fixed_point_pick_place.py",
                name="fixed_point_pick_place",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "object_name": "target_cube",
                        "carrier_entity": "piper::gripper_base",
                        "attach_offset_xyz": [0.0, 0.0, -0.075],
                        "place_xyz": [0.20, 0.20, 0.02],
                    }
                ],
            )
        ],
    )

    return LaunchDescription([gazebo_launch, pick_place_node])
