from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="ll_utilities_ros2",
                executable="port_sensor_node",
                name="port_sensor_port1",
                parameters=[
                    {
                        "port": "/dev/ttyAMA0",
                        "mode_override": -1,
                        "publish_hz": 10.0,
                        "verbose": True,
                    }
                ],
                remappings=[("sensor_data", "/port/port1/sensor_data")],
                output="screen",
            ),
            Node(
                package="ll_utilities_ros2",
                executable="port_sensor_node",
                name="port_sensor_port2",
                parameters=[
                    {
                        "port": "/dev/ttyAMA1",
                        "mode_override": -1,
                        "publish_hz": 10.0,
                        "verbose": True,
                    }
                ],
                remappings=[("sensor_data", "/port/port2/sensor_data")],
                output="screen",
            ),
            Node(
                package="ll_utilities_ros2",
                executable="port_sensor_node",
                name="port_sensor_port3",
                parameters=[
                    {
                        "port": "/dev/ttyAMA2",
                        "mode_override": -1,
                        "publish_hz": 10.0,
                        "verbose": True,
                    }
                ],
                remappings=[("sensor_data", "/port/port3/sensor_data")],
                output="screen",
            ),
            Node(
                package="ll_utilities_ros2",
                executable="port_sensor_node",
                name="port_sensor_port4",
                parameters=[
                    {
                        "port": "/dev/ttyAMA3",
                        "mode_override": -1,
                        "publish_hz": 10.0,
                        "verbose": True,
                    }
                ],
                remappings=[("sensor_data", "/port/port4/sensor_data")],
                output="screen",
            ),
        ]
    )
