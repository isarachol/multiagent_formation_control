import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

def launch_setup(context, *args, **kwargs):
    '''
    Will be called from generate_launch_description
    '''
    # Package Name
    package_name = 'multiagent_formation_control'

    # Launch Configs
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_ros2_control = LaunchConfiguration('use_ros2_control').perform(context)
    robot_name = LaunchConfiguration('robot_name').perform(context)
    robot_xyz = LaunchConfiguration('robot_xyz', default=None).perform(context)
    robot_rpy = LaunchConfiguration('robot_rpy', default=None).perform(context)

    if robot_xyz is not None:
        location = robot_xyz.split(" ")
    else:
        location = []
    if robot_rpy is not None:
        orientation = robot_rpy.split(" ")
    else:
        orientation = []

    # Robot state publisher launch
    robot_state_publisher = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory(package_name),'launch','robot_description.launch.py'
                )]), launch_arguments={'use_sim_time': use_sim_time,
                                       'use_ros2_control': use_ros2_control,
                                       'robot_name': robot_name,}.items()
    )
    robot_description_topic_name = "/" + robot_name + "/robot_description"

    # Gazebo
    gazebo_params_file = os.path.join(get_package_share_directory(package_name), 'config', 'gazebo.yaml')
    gazebo = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
                    launch_arguments={'extra_gazebo_args': '--ros-args --params-file ' + gazebo_params_file}.items())
    
    # Run the spawner node from the gazebo_ros package. The entity name doesn't really matter if you only have a single robot.
    spawn_entity = Node(package='gazebo_ros',
                        executable='spawn_entity.py',
                        name='robot_spawn_entity',
                        arguments=['-topic', robot_description_topic_name,
                                   '-entity', robot_name,
                                   '-x', location[0], '-y', location[1], '-z', location[2],
                                   '-R', orientation[0], '-P', orientation[1], '-Y', orientation[2]],
                        namespace=robot_name,
                        output='screen')

    # Run diff drive controller (velcitu command -> diff drive)
    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawn_controller_diff_cont",
        arguments=["diff_cont"],
        namespace=robot_name,
    )

    # Run joint broad controller (for updating visuals)
    joint_broad_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawn_controller_joint_broad",
        arguments=["joint_broad"],
        namespace=robot_name,
    )

    # rviz_config = os.path.join(
    #         get_package_share_directory('multiagent_formation_control'), 'config',
    #         'xmobile_agent.rviz'
    #         )

    return [robot_state_publisher,
            gazebo,
            spawn_entity,
            diff_drive_spawner,
            joint_broad_spawner,]


def generate_launch_description():
    '''
    Launch one robot in any random pose with a custom name. For now the name can only be robot_1 and robot_2.
    '''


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
            description='Give name of robot',),
        DeclareLaunchArgument(
            'robot_xyz',
            default_value='0. 0. 0.',
            description='Location of robot',),
        DeclareLaunchArgument(
            'robot_rpy',
            default_value='0. 0. 0.',
            description='Orientation of robot',),
        OpaqueFunction(function = launch_setup),
    ])
