import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Declare launch arguments for cell portability and collision checker parameters
    robot_name_arg = DeclareLaunchArgument(
        'robot_name',
        default_value='apple_picking_cell',
        description='Robot name passed to MoveItConfigsBuilder'
    )
    moveit_config_pkg_arg = DeclareLaunchArgument(
        'moveit_config_package',
        default_value='apple_picking_cell_moveit_config',
        description='MoveIt 2 configuration package name'
    )
    group_name_arg = DeclareLaunchArgument(
        'group_name',
        default_value='arm',
        description='The planning group name for the collision checker'
    )
    detailed_request_arg = DeclareLaunchArgument(
        'detailed_request',
        default_value='false',
        description='Whether to enable detailed request mode for the collision checker'
    )

    # Get config file path
    config_file = os.path.join(
        get_package_share_directory('ply_publisher_pkg'),
        'config',
        'ik_params.yaml'
    )

    def _create_collision_checker_node(context, *args, **kwargs):
        robot_name = LaunchConfiguration('robot_name').perform(context)
        moveit_config_pkg = LaunchConfiguration('moveit_config_package').perform(context)
        moveit_config = (
            MoveItConfigsBuilder(robot_name, package_name=moveit_config_pkg)
            .to_moveit_configs()
        )
        return [Node(
            package='collision_checker_server',
            executable='ik_collision_checker',
            name='ik_collision_check',
            namespace='/collision_checker',
            output='screen',
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                config_file,
                {'group_name': LaunchConfiguration('group_name')},
                {'detailed_request': LaunchConfiguration('detailed_request')}
            ]
        )]

    return LaunchDescription([
        robot_name_arg,
        moveit_config_pkg_arg,
        group_name_arg,
        detailed_request_arg,
        OpaqueFunction(function=_create_collision_checker_node)
    ])