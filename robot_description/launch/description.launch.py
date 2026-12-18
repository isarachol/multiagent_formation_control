from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')
    use_ros2_control = LaunchConfiguration('use_ros2_control')

    description_file = PathJoinSubstitution(
        [FindPackageShare("robot_description"), "urdf", "robot_car.urdf.xacro"]
    )

    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ", description_file,
            " ", "use_ros2_control:=", use_ros2_control,
            " ", "namespace:=", namespace
        ]),
        value_type=str
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher_node",
        namespace=namespace,
        output="screen",
        parameters=[{"robot_description": robot_description,
                     "frame_prefix": [namespace, "/"]}],
    )

    rviz_config = PathJoinSubstitution(
        [FindPackageShare("robot_description"), "rviz", "default.rviz"]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=['-d', rviz_config],
        output="screen" 
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_ros2_control", default_value="true"),
        DeclareLaunchArgument("namespace", default_value="robot1"),
        robot_state_publisher_node,
        rviz_node
    ])