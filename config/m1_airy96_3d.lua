-- M1 Airy96 3D Cartographer Configuration
-- Outdoor navigation with Livox non-repetitive scanning LiDAR + built-in IMU

include "map_builder.lua"
include "trajectory_builder_3d.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER_3D,

  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "body",
  odom_frame = "odom",
  provide_odom_frame = true,
  publish_frame_projected_to_2d = false,
  publish_to_tf = true,
  publish_tracked_pose = true,

  use_pose_extrapolator = true,
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,

  num_laser_scans = 0,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 1,

  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

-- ============ 3D Trajectory Builder ============
MAP_BUILDER.use_trajectory_builder_3d = true
MAP_BUILDER.num_background_threads = 4

TRAJECTORY_BUILDER_3D.min_range = 0.3
TRAJECTORY_BUILDER_3D.max_range = 50.0
TRAJECTORY_BUILDER_3D.num_accumulated_range_data = 1
TRAJECTORY_BUILDER_3D.voxel_filter_size = 0.1

-- Adaptive voxel: larger cells far away, finer near robot
TRAJECTORY_BUILDER_3D.high_resolution_adaptive_voxel_filter = {
  max_length = 2.,
  min_num_points = 150,
  max_range = 20.,
}

TRAJECTORY_BUILDER_3D.low_resolution_adaptive_voxel_filter = {
  max_length = 4.,
  min_num_points = 200,
  max_range = 50.,
}

TRAJECTORY_BUILDER_3D.use_online_correlative_scan_matching = false

TRAJECTORY_BUILDER_3D.ceres_scan_matcher = {
  occupied_space_weight_0 = 1.,
  occupied_space_weight_1 = 6.,
  intensity_cost_function_options_0 = {
    weight = 0.5,
    huber_scale = 0.3,
    intensity_threshold = 20,
  },
  translation_weight = 5.,
  rotation_weight = 4e2,
  only_optimize_yaw = false,
  ceres_solver_options = {
    use_nonmonotonic_steps = false,
    max_num_iterations = 10,
    num_threads = 1,
  },
}

TRAJECTORY_BUILDER_3D.motion_filter = {
  max_time_seconds = 1.0,
  max_distance_meters = 0.15,
  max_angle_radians = 0.01,
}

-- Submaps: one every ~9s at 10Hz (90 range data)
TRAJECTORY_BUILDER_3D.submaps = {
  high_resolution = 0.10,
  high_resolution_max_range = 20.,
  low_resolution = 0.45,
  num_range_data = 90,
  range_data_inserter = {
    hit_probability = 0.55,
    miss_probability = 0.49,
    num_free_space_voxels = 2,
    intensity_threshold = 20,
  },
}

TRAJECTORY_BUILDER_3D.use_intensities = true
TRAJECTORY_BUILDER_3D.imu_gravity_time_constant = 10.

-- ============ Pose Graph (Loop Closure) ============
POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.constraint_builder.min_score = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.60
POSE_GRAPH.optimization_problem.huber_scale = 5e2
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 10

return options
