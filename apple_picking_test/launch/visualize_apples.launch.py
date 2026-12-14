import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_pointcloud_results_dir():
    """Resolves the default PointCloud_results directory from AURORA_DATA_DIR or install metadata."""
    env_dir = os.environ.get('AURORA_DATA_DIR', '').strip()
    if env_dir:
        return env_dir
    marker = os.path.join(
        get_package_share_directory('apple_picking_test'),
        'config',
        'pointcloud_results_dir.txt',
    )
    if os.path.exists(marker):
        with open(marker, 'r', encoding='utf-8') as f:
            path = f.read().strip()
            if path:
                return path
    return ''


def generate_launch_description():
    data_dir = _default_pointcloud_results_dir()

    apple_csv_arg = DeclareLaunchArgument(
        'apple_csv',
        default_value=os.path.join(data_dir, 'results_table.csv') if data_dir else '',
        description='Path to detected apples CSV file (PointCloud_results/results_table*.csv or sample_apples.csv)'
    )
    translation_yaml_arg = DeclareLaunchArgument(
        'translation_yaml',
        default_value='',
        description='Optional path to translation YAML (defaults to ply_publisher_pkg/config/translation.yaml)'
    )
    base_frame_arg = DeclareLaunchArgument(
        'base_frame_id',
        default_value='world',
        description='Coordinate base frame ID (default: world)'
    )
    apply_ps_service_arg = DeclareLaunchArgument(
        'apply_planning_scene_service',
        default_value='/apply_planning_scene',
        description='MoveIt ApplyPlanningScene service name'
    )
    apple_radius_arg = DeclareLaunchArgument(
        'apple_radius',
        default_value='0.0',
        description='Fixed radius override in meters (0.0 uses CSV diameter/2)'
    )
    max_apple_radius_arg = DeclareLaunchArgument(
        'max_apple_radius',
        default_value='0.064',
        description='Maximum apple radius (meters) when loading results_table CSVs'
    )
    set_colors_arg = DeclareLaunchArgument(
        'set_colors',
        default_value='true',
        description='Color apple collision objects green in RViz'
    )
    clear_apples_arg = DeclareLaunchArgument(
        'clear_apples',
        default_value='false',
        description='Set true to clear all apples from the planning scene'
    )
    keep_alive_arg = DeclareLaunchArgument(
        'keep_alive',
        default_value='false',
        description='Keep node alive after applying apples to the planning scene'
    )

    node = Node(
        package='apple_picking_test',
        executable='visualize_apples',
        name='visualize_apples',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'apple_csv_path': LaunchConfiguration('apple_csv'),
            'translation_yaml_path': LaunchConfiguration('translation_yaml'),
            'base_frame_id': LaunchConfiguration('base_frame_id'),
            'apply_planning_scene_service': LaunchConfiguration('apply_planning_scene_service'),
            'apple_radius': LaunchConfiguration('apple_radius'),
            'max_apple_radius': LaunchConfiguration('max_apple_radius'),
            'set_colors': LaunchConfiguration('set_colors'),
            'clear_apples': LaunchConfiguration('clear_apples'),
            'keep_alive': LaunchConfiguration('keep_alive'),
        }]
    )

    return LaunchDescription([
        apple_csv_arg,
        translation_yaml_arg,
        base_frame_arg,
        apply_ps_service_arg,
        apple_radius_arg,
        max_apple_radius_arg,
        set_colors_arg,
        clear_apples_arg,
        keep_alive_arg,
        node,
    ])
