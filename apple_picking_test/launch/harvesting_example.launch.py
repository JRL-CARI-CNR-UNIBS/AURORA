import atexit
import os
import tempfile
import yaml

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
        description='Optional override path to target CSV (40-column PointCloud_results/results_table*.csv [default] or 6-column sample_apples.csv)'
    )
    translation_yaml_arg = DeclareLaunchArgument(
        'translation_yaml_path',
        default_value='',
        description='Optional override path to translation YAML (defaults to ply_publisher_pkg/config/translation.yaml)'
    )
    robot_base_link_arg = DeclareLaunchArgument(
        'robot_base_link',
        default_value='',
        description='Optional override for robot base link used to orient nominal apple approach poses'
    )
    execute_trajectory_arg = DeclareLaunchArgument(
        'execute_trajectory',
        default_value='',
        description='Optional boolean override (true/false) to execute planned trajectories via MoveIt /execute_trajectory'
    )
    retract_to_start_arg = DeclareLaunchArgument(
        'retract_to_start',
        default_value='',
        description='Optional boolean override (true/false) to retract along reversed path after each pick when executing'
    )

    def _create_node(context, *args, **kwargs):
        robot_name = LaunchConfiguration('robot_name').perform(context).strip()
        moveit_pkg = LaunchConfiguration('moveit_config_package').perform(context).strip()
        moveit_config = MoveItConfigsBuilder(robot_name, package_name=moveit_pkg).to_moveit_configs()

        cli_overrides = {
            'mirrt_params_file': LaunchConfiguration('mirrt_params_file').perform(context).strip(),
        }
        for arg_name in ('apples_csv_path', 'translation_yaml_path', 'robot_base_link'):
            val = LaunchConfiguration(arg_name).perform(context).strip()
            if val:
                cli_overrides[arg_name] = val
        for bool_arg_name in ('execute_trajectory', 'retract_to_start'):
            val = LaunchConfiguration(bool_arg_name).perform(context).strip()
            if val:
                cli_overrides[bool_arg_name] = val.lower() in ('true', '1', 'yes')

        # Write CLI overrides into a temporary node-scoped YAML so they always take precedence
        # over node-scoped keys in params_file (plain Python dicts merge under '/**').
        override_doc = {
            '/**': {'ros__parameters': dict(cli_overrides)},
            'fruit_aware_harvesting_example': {'ros__parameters': dict(cli_overrides)},
            '/fruit_aware_harvesting_example': {'ros__parameters': dict(cli_overrides)},
        }
        with tempfile.NamedTemporaryFile(
            mode='w',
            prefix='aurora_harvesting_overrides_',
            suffix='.yaml',
            delete=False,
        ) as override_file:
            yaml.safe_dump(override_doc, override_file, default_flow_style=False)
            override_file_path = override_file.name
        atexit.register(lambda p=override_file_path: os.path.exists(p) and os.unlink(p))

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
                override_file_path,
            ],
        )]

    return LaunchDescription([
        robot_name_arg,
        moveit_config_pkg_arg,
        params_file_arg,
        mirrt_params_arg,
        apples_csv_arg,
        translation_yaml_arg,
        robot_base_link_arg,
        execute_trajectory_arg,
        retract_to_start_arg,
        OpaqueFunction(function=_create_node),
    ])
