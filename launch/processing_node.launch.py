from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions   import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    pcl_data_path = LaunchConfiguration('data_path')
    pcl_data_path_launch_arg = DeclareLaunchArgument(
        'data_path',
        default_value='./pcl_data'
    )
    return LaunchDescription([
        Node(
            package='pointcloud_pipeline',
            executable='perception_node',
            name='perception_node',
            output='screen',
            parameters=[
                {"cloud_topic": "/cloud"},
                {"world_frame": "utm"},
                {"map_frame": "world"},
                {"lidar_frame": "cloud"},
                {"voxel_leaf_size": 0.02}, # m
                {"x_filter_min": -20.0},    # m
                {"x_filter_max": 20.0},     # m
                {"y_filter_min": -3.0},    # m
                {"y_filter_max": 3.0},     # m
                {"z_filter_min": -5.0},    # m
                {"z_filter_max": 5.0},     # m
                {"x_inv_filter_min": -0.6},    # m -0.4 m seems to lead to self-detection; -0.6 m seems ok
                {"x_inv_filter_max": 0.2},     # m  0.1 m seems to lead to self-detection
                {"y_inv_filter_min": -0.6},    # m -0.4m leads to self-detection
                {"y_inv_filter_max": 0.6},     # m 0.4m leads to self-detection
                {"z_inv_filter_min": -0.8},    # m
                {"z_inv_filter_max": 0.5},     # m
                {"plane_max_iterations": 100},
                {"plane_distance_threshold": 0.03},
                {"cluster_tolerance": 0.02},
                {"cluster_min_size": 1},
                {"cluster_max_size": 10000},
                {"pcl_data_path": pcl_data_path}
            ]
        )
     ])
