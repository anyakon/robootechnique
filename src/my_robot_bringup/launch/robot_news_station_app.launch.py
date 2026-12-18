from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    robot_news_station_nodes = []

    robots = [
        "Giskard",
        "BB8",
        "Daneel",
        "Jander",
        "C3PO"
    ]

    for robot in robots:
        node = Node(
            package='my_py_pkg',
            executable='robot_news_station',
            name='robot_news_station_' + robot.lower(),
            parameters=[
                {'robot_name': robot}
            ]
        )
        robot_news_station_nodes.append(node)

    smartphone = Node(
        package='my_py_pkg',
        executable='smartphone',
    )

    for node in robot_news_station_nodes:
        ld.add_action(node)

    ld.add_action(smartphone)
    return ld
