import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    pkg_share = get_package_share_directory('apple_picking_test')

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
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share, 'config', 'example_params.yaml'),
        description='Path to ROS 2 parameter YAML for fruit_aware_harvesting_example'
    )
    mirrt_params_arg = DeclareLaunchArgument(
        'mirrt_params_file',
        default_value=os.path.join(pkg_share, 'config', 'mirrt_params.yaml'),
        description='Path to MIRRT* solver parameter YAML'
    )
    apples_csv_arg = DeclareLaunchArgument(
        'apples_csv_path',
        default_value='',
        description='Optional override path to target CSV (id,x,y,z,radius,quality_cost)'
    )

    def _create_node(context, *args, **kwargs):
        robot_name = LaunchConfiguration('robot_name').perform(context).strip()
        moveit_pkg = LaunchConfiguration('moveit_config_package').perform(context).strip()
        moveit_config = MoveItConfigsBuilder(robot_name, package_name=moveit_pkg).to_moveit_configs()

        overrides = {'mirrt_params_file': LaunchConfiguration('mirrt_params_file').perform(context).strip()}
        apples_csv = LaunchConfiguration('apples_csv_path').perform(context).strip()
        if apples_csv:
            overrides['apples_csv_path'] = apples_csv

        return [Node(
            package='apple_picking_test',
            executable='fruit_aware_harvesting_example',
            name='fruit_aware_harvesting_example',
            output='screen',
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                LaunchConfiguration('params_file').perform(context).strip(),
                overrides,
            ],
        )]

    return LaunchDescription([
        robot_name_arg,
        moveit_config_pkg_arg,
        params_file_arg,
        mirrt_params_arg,
        apples_csv_arg,
        OpaqueFunction(function=_create_node),
    ])
