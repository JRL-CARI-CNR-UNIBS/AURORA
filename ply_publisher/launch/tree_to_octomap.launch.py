import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def _default_pointcloud_results_dir():
    """Resolves the default PointCloud_results directory from AURORA_DATA_DIR or install metadata."""
    env_dir = os.environ.get('AURORA_DATA_DIR', '').strip()
    if env_dir:
        return env_dir
    marker = os.path.join(
        get_package_share_directory('ply_publisher_pkg'),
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

    # 1. Declare Launch Arguments (Command line variables)
    ply_file_arg = DeclareLaunchArgument(
        'ply_file',
        default_value=os.path.join(data_dir, 'pointcloud_corrected.ply') if data_dir else '',
        description='Absolute path to your canopy point-cloud PLY file'
    )

    leaf_size_arg = DeclareLaunchArgument(
        'leaf_size',
        default_value='0.01',
        description='Leaf size for the VoxelGrid downsampling filter in meters'
    )

    apple_csv_arg = DeclareLaunchArgument(
        'apple_csv',
        default_value=os.path.join(data_dir, 'results_table.csv') if data_dir else '',
        description='Optional path to detected apples CSV file (used when filter_apples:=true)'
    )

    translation_yaml_arg = DeclareLaunchArgument(
        'translation_yaml',
        default_value='',
        description='Optional path to translation YAML (defaults to ply_publisher_pkg/config/translation.yaml)'
    )

    base_frame_arg = DeclareLaunchArgument(
        'base_frame_id',
        default_value='world',
        description='Fixed planning frame ID for the OctoMap and Planning Scene'
    )

    filter_apples_arg = DeclareLaunchArgument(
        'filter_apples',
        default_value='true',
        description='Whether to filter out point cloud points around detected apples'
    )

    apple_margin_arg = DeclareLaunchArgument(
        'apple_margin',
        default_value='0.08',
        description='Radial margin (in meters) around each apple radius to remove points'
    )

    max_apple_radius_arg = DeclareLaunchArgument(
        'max_apple_radius',
        default_value='0.08',
        description='Maximum radius (in meters) to consider an apple valid for filtering'
    )

    publish_unfiltered_arg = DeclareLaunchArgument(
        'publish_unfiltered',
        default_value='true',
        description='Whether to also launch an OctoMap server for the unfiltered octree'
    )

    remove_outliers_arg = DeclareLaunchArgument(
        'remove_outliers',
        default_value='true',
        description='Whether to strip individually-isolated stray points from the raw point cloud'
    )

    outlier_radius_arg = DeclareLaunchArgument(
        'outlier_radius',
        default_value='0.1',
        description='Search radius (in meters) used to count neighbors for outlier removal'
    )

    outlier_min_neighbors_arg = DeclareLaunchArgument(
        'outlier_min_neighbors',
        default_value='3',
        description='Minimum number of neighbors within outlier_radius for a point to be kept'
    )

    remove_isolated_clusters_arg = DeclareLaunchArgument(
        'remove_isolated_clusters',
        default_value='true',
        description='Whether to strip small disconnected point clusters ("micro cubes" attached to nothing) '
                    'from the downsampled cloud, after outlier removal'
    )

    cluster_tolerance_arg = DeclareLaunchArgument(
        'cluster_tolerance',
        default_value='0.02',
        description='Max distance (in meters) between points for them to be considered part of the same cluster'
    )

    min_cluster_size_arg = DeclareLaunchArgument(
        'min_cluster_size',
        default_value='20',
        description='Minimum number of points a cluster must have to be kept'
    )

    push_to_planning_scene_arg = DeclareLaunchArgument(
        'push_to_planning_scene',
        default_value='true',
        description='Whether to push the filtered octomap into the MoveIt planning scene via '
                    '/apply_planning_scene once it is published (one-shot: applies the first '
                    'octomap it receives, then exits)'
    )

    return LaunchDescription([
        ply_file_arg,
        leaf_size_arg,
        apple_csv_arg,
        translation_yaml_arg,
        base_frame_arg,
        filter_apples_arg,
        apple_margin_arg,
        max_apple_radius_arg,
        publish_unfiltered_arg,
        remove_outliers_arg,
        outlier_radius_arg,
        outlier_min_neighbors_arg,
        remove_isolated_clusters_arg,
        cluster_tolerance_arg,
        min_cluster_size_arg,
        push_to_planning_scene_arg,

        # 2. Static TF Publisher (base_frame_id -> sensor_link)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', LaunchConfiguration('base_frame_id'), 'sensor_link']
        ),

        # 3. Your custom PLY Publisher Node
        Node(
            package='ply_publisher_pkg',
            executable='ply_publisher',
            name='ply_publisher',
            parameters=[{
                'ply_file_path': LaunchConfiguration('ply_file'),
                'leaf_size': LaunchConfiguration('leaf_size'),
                'apple_csv_path': LaunchConfiguration('apple_csv'),
                'translation_yaml_path': LaunchConfiguration('translation_yaml'),
                'filter_apples': LaunchConfiguration('filter_apples'),
                'apple_margin': LaunchConfiguration('apple_margin'),
                'max_apple_radius': LaunchConfiguration('max_apple_radius'),
                'remove_outliers': LaunchConfiguration('remove_outliers'),
                'outlier_radius': LaunchConfiguration('outlier_radius'),
                'outlier_min_neighbors': LaunchConfiguration('outlier_min_neighbors'),
                'remove_isolated_clusters': LaunchConfiguration('remove_isolated_clusters'),
                'cluster_tolerance': LaunchConfiguration('cluster_tolerance'),
                'min_cluster_size': LaunchConfiguration('min_cluster_size'),
            }]
        ),

        # 4. OctoMap Server Node (Filtered Octree -> /octomap_full)
        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            output='screen',
            remappings=[
                ('cloud_in', 'pc_trees')
            ],
            parameters=[
                {'frame_id': LaunchConfiguration('base_frame_id')},
                {'base_frame_id': LaunchConfiguration('base_frame_id')},
                # Match OctoMap's internal resolution to the incoming VoxelGrid leaf size
                {'resolution': LaunchConfiguration('leaf_size')},
                {'sensor_model.max_range': 50.0},
                {'latch': True}
            ]
        ),

        # 5. OctoMap Server Node (Unfiltered Octree -> /octomap_full_unfiltered)
        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server_unfiltered',
            output='screen',
            condition=IfCondition(LaunchConfiguration('publish_unfiltered')),
            remappings=[
                ('cloud_in', 'pc_trees_unfiltered'),
                ('octomap_full', 'octomap_full_unfiltered'),
                ('octomap_binary', 'octomap_binary_unfiltered'),
                ('occupied_cells_vis_array', 'occupied_cells_vis_array_unfiltered'),
                ('octomap_point_cloud_centers', 'octomap_point_cloud_centers_unfiltered'),
            ],
            parameters=[
                {'frame_id': LaunchConfiguration('base_frame_id')},
                {'base_frame_id': LaunchConfiguration('base_frame_id')},
                {'resolution': LaunchConfiguration('leaf_size')},
                {'sensor_model.max_range': 50.0},
                {'latch': True}
            ]
        ),

        # 6. One-shot bridge: applies the first /octomap_full message it receives to the MoveIt
        # planning scene via /apply_planning_scene, then exits. Without this, the octomap is
        # published and visible in RViz but never actually used for collision checking.
        Node(
            package='ply_publisher_pkg',
            executable='octomap_to_planning_scene',
            name='octomap_to_planning_scene',
            output='screen',
            condition=IfCondition(LaunchConfiguration('push_to_planning_scene')),
            parameters=[
                {'octomap_topic': 'octomap_full'},
                {'service_name': 'apply_planning_scene'},
                {'base_frame_id': LaunchConfiguration('base_frame_id')},
                {'translation_yaml_path': LaunchConfiguration('translation_yaml')},
            ]
        )
    ])