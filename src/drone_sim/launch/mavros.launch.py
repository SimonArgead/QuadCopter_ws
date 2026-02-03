from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="mavros",
            executable="mavros_node",
            namespace="hexapod",
            output="screen",
            parameters=[
                {"fcu_url": "udp://127.0.0.1:14540@"},
                {"gcs_url": ""},
                {"target_system_id": 1},
                {"target_component_id": 1},
                {"system_id": 1},
                {"component_id": 1},
            ]
        )
    ])

