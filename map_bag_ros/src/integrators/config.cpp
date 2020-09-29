//
// Created by Stefan Fabian.
//

#include "map_bag_ros/integrators/config.hpp"

#include <cmath>

#include <map_bag/integrators/sensor.hpp>

namespace map_bag_ros::integrators
{

namespace
{

void loadPoseFallback( const YAML::Node &n, map_bag::integrators::PoseFallbackParams &p )
{
  p.sigma_0_sq = n["sigma_0_sq"].as<float>( p.sigma_0_sq );
  p.k1 = n["k1"].as<float>( p.k1 );
}

void loadLidarNoiseModel( const YAML::Node &n, map_bag::integrators::LidarNoiseModel &m )
{
  m.base_variance = n["base_variance"].as<float>( m.base_variance );
  m.range_coefficient = n["range_coefficient"].as<float>( m.range_coefficient );
  m.angular_noise = n["angular_noise"].as<float>( m.angular_noise );
  if ( const YAML::Node pf = n["pose_fallback"] ) {
    loadPoseFallback( pf, m.pose_fallback );
  }
}

void loadDepthCameraNoiseModel( const YAML::Node &n, map_bag::integrators::DepthCameraNoiseModel &m )
{
  m.focal_length_px = n["focal_length_px"].as<float>( m.focal_length_px );
  m.baseline_m = n["baseline_m"].as<float>( m.baseline_m );
  m.disparity_sigma_px = n["disparity_sigma_px"].as<float>( m.disparity_sigma_px );
  m.axial_sigma_0_sq = n["axial_sigma_0_sq"].as<float>( m.axial_sigma_0_sq );
  m.angular_noise = n["angular_noise"].as<float>( m.angular_noise );
  if ( const YAML::Node pf = n["pose_fallback"] ) {
    loadPoseFallback( pf, m.pose_fallback );
  }
}

void loadToFDepthCameraNoiseModel( const YAML::Node &n,
                                   map_bag::integrators::ToFDepthCameraNoiseModel &m )
{
  m.axial_sigma_0_sq = n["axial_sigma_0_sq"].as<float>( m.axial_sigma_0_sq );
  m.axial_k_lin = n["axial_k_lin"].as<float>( m.axial_k_lin );
  m.axial_k_quad = n["axial_k_quad"].as<float>( m.axial_k_quad );
  m.angular_noise = n["angular_noise"].as<float>( m.angular_noise );
  if ( const YAML::Node pf = n["pose_fallback"] ) {
    loadPoseFallback( pf, m.pose_fallback );
  }
}

} // namespace

void loadIntegratorSettings( const YAML::Node &config,
                             map_bag::integrators::IntegratorSettings &settings )
{
  settings.max_map_size = config["max_map_size"].as<double>( settings.max_map_size );
  settings.max_height_difference_up =
      config["max_height_difference_up"].as<double>( settings.max_height_difference_up );
  settings.max_height_difference_down =
      config["max_height_difference_down"].as<double>( settings.max_height_difference_down );
  settings.force_single_map = config["force_single_map"].as<bool>( settings.force_single_map );
  settings.enable_debug = config["enable_debug"].as<bool>( settings.enable_debug );
}

void loadWavefrontIntegratorSettings(
    const YAML::Node &config, map_bag::integrators::wavefront::WavefrontIntegratorSettings &settings )
{
  loadIntegratorSettings( config, settings );
  settings.split_threshold = config["split_threshold"].as<float>( settings.split_threshold );
  settings.traversable_height_threshold =
      config["traversable_height_threshold"].as<float>( settings.traversable_height_threshold );
  settings.patch_max_height = config["patch_max_height"].as<float>( settings.patch_max_height );
  settings.patch_size_m = config["patch_size_m"].as<float>( settings.patch_size_m );
  settings.max_candidates = config["max_candidates"].as<size_t>( settings.max_candidates );
  settings.eviction_distance_decay_rate =
      config["eviction_distance_decay_rate"].as<float>( settings.eviction_distance_decay_rate );
  settings.eviction_time_decay_rate =
      config["eviction_time_decay_rate"].as<float>( settings.eviction_time_decay_rate );
  settings.eviction_floor_preference_multiplier =
      config["eviction_floor_preference_multiplier"].as<float>(
          settings.eviction_floor_preference_multiplier );
  settings.eviction_known_percentage_multiplier =
      config["eviction_known_percentage_multiplier"].as<float>(
          settings.eviction_known_percentage_multiplier );
  settings.kalman_gate_std_devs =
      config["kalman_gate_std_devs"].as<float>( settings.kalman_gate_std_devs );
  settings.freespace_merge_threshold =
      config["freespace_merge_threshold"].as<float>( settings.freespace_merge_threshold );
  settings.min_cells_for_merge =
      config["min_cells_for_merge"].as<int>( settings.min_cells_for_merge );
  settings.map_creation_min_ground_patches =
      config["map_creation_min_ground_patches"].as<int>( settings.map_creation_min_ground_patches );
  settings.map_creation_sensor_adjacency_patches =
      config["map_creation_sensor_adjacency_patches"].as<int>(
          settings.map_creation_sensor_adjacency_patches );
  settings.candidate_ceiling_eviction_grace_seconds =
      config["candidate_ceiling_eviction_grace_seconds"].as<int>(
          settings.candidate_ceiling_eviction_grace_seconds );
  settings.map_idle_timeout = config["map_idle_timeout"].as<int>( settings.map_idle_timeout );
  settings.patch_merge_discard_if_below_known_ratio =
      config["patch_merge_discard_if_below_known_ratio"].as<float>(
          settings.patch_merge_discard_if_below_known_ratio );
  if ( config["clearance_min_obstacle_size"].IsDefined() ) {
    const double clearance_min_obstacle_size = config["clearance_min_obstacle_size"].as<double>();
    settings.clearance_min_obstacle_size_squared =
        clearance_min_obstacle_size * clearance_min_obstacle_size;
  }
  if ( config["clearance_no_hits_probability"].IsDefined() ) {
    const float clearance_no_hits_probability = config["clearance_no_hits_probability"].as<float>();
    settings.clearance_min_expected_hits = -std::log( 1.0f - clearance_no_hits_probability );
  }
}

void loadSensor( const YAML::Node &node, Sensor &s )
{
  s.topic = node["topic"].as<std::string>();
  s.frame_id = node["frame_id"].as<std::string>( "" );
  s.type = map_bag::integrators::sensor_type_from_string( node["type"].as<std::string>() );
  s.min_distance_to_sensor = node["min_distance_to_sensor"].as<float>( s.min_distance_to_sensor );
  s.max_distance_to_sensor = node["max_distance_to_sensor"].as<float>( s.max_distance_to_sensor );
  s.horizontal_fov_min = node["horizontal_fov_min"].as<float>( s.horizontal_fov_min );
  s.horizontal_fov_max = node["horizontal_fov_max"].as<float>( s.horizontal_fov_max );
  s.vertical_fov_min = node["vertical_fov_min"].as<float>( s.vertical_fov_min );
  s.vertical_fov_max = node["vertical_fov_max"].as<float>( s.vertical_fov_max );
  s.updateFovSolidAngle();
  s.points_per_scan = node["points_per_scan"].as<int>( s.points_per_scan );

  const YAML::Node nm = node["noise_model"];
  switch ( s.type ) {
  case map_bag::integrators::SensorType::LIDAR: {
    auto m = std::make_shared<map_bag::integrators::LidarNoiseModel>();
    if ( nm ) {
      loadLidarNoiseModel( nm, *m );
    }
    s.noise_model = std::move( m );
    break;
  }
  case map_bag::integrators::SensorType::DEPTH_CAMERA: {
    auto m = std::make_shared<map_bag::integrators::DepthCameraNoiseModel>();
    if ( nm ) {
      loadDepthCameraNoiseModel( nm, *m );
    }
    s.noise_model = std::move( m );
    break;
  }
  case map_bag::integrators::SensorType::TOF_DEPTH_CAMERA: {
    auto m = std::make_shared<map_bag::integrators::ToFDepthCameraNoiseModel>();
    if ( nm ) {
      loadToFDepthCameraNoiseModel( nm, *m );
    }
    s.noise_model = std::move( m );
    break;
  }
  case map_bag::integrators::SensorType::INVALID:
    throw std::runtime_error( "Invalid sensor type in config. Unknown type: " +
                              node["type"].as<std::string>() );
  }
}

} // namespace map_bag_ros::integrators
