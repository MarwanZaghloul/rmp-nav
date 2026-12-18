"""Launch the RMP-Nav local planner.

Also publishes the static sensor->vehicle and sensor->camera transforms that the
CMU autonomous exploration environment otherwise gets from its local planner.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('rmp_planner_ros'), 'config', 'rmp_planner_params.yaml')

    args = [
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Planner parameter file (see config/ and config/environments/)'),
        DeclareLaunchArgument(
            'publish_static_tf', default_value='true',
            description='Publish the static sensor->vehicle and sensor->camera transforms'),
        DeclareLaunchArgument(
            'sensorOffsetX', default_value='0.0',
            description='X offset of the sensor from the vehicle frame [m]'),
        DeclareLaunchArgument(
            'sensorOffsetY', default_value='0.0',
            description='Y offset of the sensor from the vehicle frame [m]'),
        DeclareLaunchArgument(
            'cameraOffsetZ', default_value='0.0',
            description='Z offset of the camera from the sensor frame [m]'),
    ]

    planner_node = Node(
        package='rmp_planner_ros',
        executable='rmp_planner_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
    )

    vehicle_trans_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='vehicleTransPublisher',
        condition=IfCondition(LaunchConfiguration('publish_static_tf')),
        arguments=[
            PythonExpression(['-', LaunchConfiguration('sensorOffsetX')]),
            PythonExpression(['-', LaunchConfiguration('sensorOffsetY')]),
            '0', '0', '0', '0',
            '/sensor', '/vehicle',
        ],
    )

    sensor_trans_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='sensorTransPublisher',
        condition=IfCondition(LaunchConfiguration('publish_static_tf')),
        arguments=[
            '0', '0', LaunchConfiguration('cameraOffsetZ'),
            '-1.5707963', '0', '-1.5707963',
            '/sensor', '/camera',
        ],
    )

    return LaunchDescription(args + [planner_node, vehicle_trans_publisher, sensor_trans_publisher])
