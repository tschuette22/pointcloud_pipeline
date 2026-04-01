#  pointcloud_pipeline

Repository with pointcloud pipeline package for project LANARVi in ROS2.

# How to run the test

1. Build the package - ```colcon build```.

2. Source workspace - ```source install/setup.bash```.

3. Run the launch_file, specify the path with argument data_path where pcl data can be stored - ```ros2 launch pointcloud_pipeline processing_node.launch.py data_path:='/path/to/directory/'```.

# Code Functionality

## Overview

The package contains a single ROS2 node, `PerceptionNode` (`src/perception_node.cpp`), that receives raw 3D point clouds, filters them, saves them to disk, and republishes the filtered result.

## Processing Pipeline

### 1. Input
The node subscribes to a `sensor_msgs/PointCloud2` topic (default: `/cloud`). Each incoming message triggers the `cloud_callback`.

### 2. CropBox Filters
Two sequential PCL `CropBox` filters are applied to the incoming cloud:

- **Outer box (region of interest):** Retains only points within the configured `x/y/z_filter_min` – `x/y/z_filter_max` bounds. This limits processing to a relevant area around the sensor (default: ±20 m in X, ±3 m in Y, ±5 m in Z).

- **Inner box (self-exclusion):** With `setNegative(true)`, removes points that fall *inside* the `x/y/z_inv_filter_min` – `x/y/z_inv_filter_max` box from the result of the first filter. This strips reflections from the vehicle's own body to prevent self-detection.

### 3. TF Transform Lookup
The node looks up the transform from `lidar_frame` → `map_frame` at the exact timestamp of the incoming cloud (with a 0.2 s timeout). The resulting translation and quaternion are used to georeference the saved point cloud.

### 4. PCD File Saving
Each filtered cloud is saved to disk as a `.pcd` file in `pcl_data_path`. The filename is the nanosecond timestamp of the cloud header (e.g., `1234567890.pcd`). The sensor origin and orientation from the TF lookup are embedded in the PCD file.

### 5. Filtered Cloud Publishing
The filtered `PointXYZ` cloud is converted back to a `sensor_msgs/PointCloud2` message, stamped with the current time, and published on the `filtered_cloud` topic in the `map_frame`.

### 6. Transform File (startup)
On node startup, `tf_writer()` looks up the transform from `world_frame` → `map_frame` and writes it as a single comma-separated line (`tx,ty,tz,rx,ry,rz,rw`) to `transform.txt` in `pcl_data_path`. If the transform is unavailable, a default identity-like transform (`0.0,0.0,0.0,0.0,0.0,0.0,1.0`) is written instead.

## Parameters

All parameters can be set via the launch file (`launch/processing_node.launch.py`).

| Parameter | Default | Description |
|---|---|---|
| `cloud_topic` | `/cloud` | Input `PointCloud2` topic |
| `world_frame` | `utm` | Top-level world TF frame |
| `map_frame` | `world` | Map TF frame |
| `lidar_frame` | `cloud` | Sensor TF frame |
| `pcl_data_path` | `./pcl_data` | Output directory for `.pcd` files and `transform.txt` |
| `voxel_leaf_size` | `0.02` | Voxel grid leaf size (m) — declared but not applied in the current pipeline |
| `x/y/z_filter_min/max` | see launch file | Outer CropBox bounds (region of interest) |
| `x/y/z_inv_filter_min/max` | see launch file | Inner CropBox bounds (self-exclusion zone) |
| `plane_max_iterations` | `100` | RANSAC max iterations — declared for future plane segmentation |
| `plane_distance_threshold` | `0.03` | RANSAC distance threshold — declared for future plane segmentation |
| `cluster_tolerance` | `0.02` | Euclidean cluster tolerance — declared for future clustering |
| `cluster_min/max_size` | `1` / `10000` | Cluster size bounds — declared for future clustering |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `cloud_topic` (default `/cloud`) | `sensor_msgs/PointCloud2` | Subscribed |
| `filtered_cloud` | `sensor_msgs/PointCloud2` | Published |