import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

import xacro


def launch_setup(context, *args, **kwargs):
    '''
    Will be called from generate_launch_description through OpaqueFunction instead of declarative
    This allows the launch configurations to be used as strings in python functions, e.g. loops
    '''
    # Package Name
    package_name = 'multiagent_formation_control'

    # Launch Configs
    use_sim_time = LaunchConfiguration('use_sim_time')
    robot_name = LaunchConfiguration('robot_name').perform(context)
    use_ros2_control = LaunchConfiguration('use_ros2_control').perform(context)

    # Process the URDF file from XACRO
    pkg_path = os.path.join(get_package_share_directory(package_name))
    xacro_file_path = os.path.join(pkg_path,'description','robot_car.urdf.xacro')
    robot_description = xacro.process_file(xacro_file_path, mappings={'use_ros2_control': use_ros2_control,
                                                                      'robot_name': robot_name,}).toxml()

    # Create a robot_state_publisher node
    params = {'robot_description': robot_description, 'use_sim_time': use_sim_time,}
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[params],
        namespace=robot_name,
    )

    return [robot_state_publisher_node]

def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'use_ros2_control',
            default_value='true',
            description='Use ros2_control if true'),
        DeclareLaunchArgument(
            'robot_name',
            default_value='robot_1',
            description='Give name of multiple robots',),
        OpaqueFunction(function = launch_setup),
    ])
