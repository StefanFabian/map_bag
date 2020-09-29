//
// Tests for map_bag_ros::integrators::loadSensor — verify noise model is
// instantiated to match the configured sensor type, and YAML noise_model
// overrides are applied.
//

#include "map_bag_ros/integrators/config.hpp"

#include <map_bag/integrators/noise_models/depth_camera_noise_model.hpp>
#include <map_bag/integrators/noise_models/lidar_noise_model.hpp>
#include <map_bag/integrators/noise_models/tof_depth_camera_noise_model.hpp>

#include <gtest/gtest.h>

namespace mbi = map_bag::integrators;

namespace
{

template<class T>
const T *cast( const std::shared_ptr<const mbi::SensorNoiseModel> &nm )
{
  return dynamic_cast<const T *>( nm.get() );
}

} // namespace

TEST( LoadSensor, LidarType_AssignsLidarNoiseModelWithDefaults )
{
  const YAML::Node n = YAML::Load( R"yaml(
type: lidar
topic: /scan
)yaml" );

  map_bag_ros::integrators::Sensor s;
  map_bag_ros::integrators::loadSensor( n, s );

  EXPECT_EQ( s.type, mbi::SensorType::LIDAR );
  EXPECT_EQ( s.topic, "/scan" );
  const auto *m = cast<mbi::LidarNoiseModel>( s.noise_model );
  ASSERT_NE( m, nullptr );
  const mbi::LidarNoiseModel def;
  EXPECT_FLOAT_EQ( m->base_variance, def.base_variance );
  EXPECT_FLOAT_EQ( m->range_coefficient, def.range_coefficient );
  EXPECT_FLOAT_EQ( m->angular_noise, def.angular_noise );
  EXPECT_FLOAT_EQ( m->pose_fallback.sigma_0_sq, def.pose_fallback.sigma_0_sq );
  EXPECT_FLOAT_EQ( m->pose_fallback.k1, def.pose_fallback.k1 );
}

TEST( LoadSensor, DepthCameraType_AssignsDepthCameraNoiseModelWithDefaults )
{
  const YAML::Node n = YAML::Load( R"yaml(
type: depth_camera
topic: /depth/points
)yaml" );

  map_bag_ros::integrators::Sensor s;
  map_bag_ros::integrators::loadSensor( n, s );

  EXPECT_EQ( s.type, mbi::SensorType::DEPTH_CAMERA );
  const auto *m = cast<mbi::DepthCameraNoiseModel>( s.noise_model );
  ASSERT_NE( m, nullptr );
  const mbi::DepthCameraNoiseModel def;
  EXPECT_FLOAT_EQ( m->focal_length_px, def.focal_length_px );
  EXPECT_FLOAT_EQ( m->baseline_m, def.baseline_m );
  EXPECT_FLOAT_EQ( m->disparity_sigma_px, def.disparity_sigma_px );
  EXPECT_FLOAT_EQ( m->axial_sigma_0_sq, def.axial_sigma_0_sq );
  EXPECT_FLOAT_EQ( m->angular_noise, def.angular_noise );
}

TEST( LoadSensor, ToFDepthCameraType_AssignsToFDepthCameraNoiseModelWithDefaults )
{
  const YAML::Node n = YAML::Load( R"yaml(
type: tof_depth_camera
topic: /tof/points
)yaml" );

  map_bag_ros::integrators::Sensor s;
  map_bag_ros::integrators::loadSensor( n, s );

  EXPECT_EQ( s.type, mbi::SensorType::TOF_DEPTH_CAMERA );
  const auto *m = cast<mbi::ToFDepthCameraNoiseModel>( s.noise_model );
  ASSERT_NE( m, nullptr );
  const mbi::ToFDepthCameraNoiseModel def;
  EXPECT_FLOAT_EQ( m->axial_sigma_0_sq, def.axial_sigma_0_sq );
  EXPECT_FLOAT_EQ( m->axial_k_lin, def.axial_k_lin );
  EXPECT_FLOAT_EQ( m->axial_k_quad, def.axial_k_quad );
  EXPECT_FLOAT_EQ( m->angular_noise, def.angular_noise );
}

TEST( LoadSensor, LidarOverridesAppliedFromYaml )
{
  const YAML::Node n = YAML::Load( R"yaml(
type: lidar
topic: /scan
noise_model:
  base_variance: 0.5
  range_coefficient: 0.25
  angular_noise: 0.1
  pose_fallback:
    sigma_0_sq: 0.4
    k1: 0.2
)yaml" );

  map_bag_ros::integrators::Sensor s;
  map_bag_ros::integrators::loadSensor( n, s );

  const auto *m = cast<mbi::LidarNoiseModel>( s.noise_model );
  ASSERT_NE( m, nullptr );
  EXPECT_FLOAT_EQ( m->base_variance, 0.5f );
  EXPECT_FLOAT_EQ( m->range_coefficient, 0.25f );
  EXPECT_FLOAT_EQ( m->angular_noise, 0.1f );
  EXPECT_FLOAT_EQ( m->pose_fallback.sigma_0_sq, 0.4f );
  EXPECT_FLOAT_EQ( m->pose_fallback.k1, 0.2f );
}

TEST( LoadSensor, DepthCameraOverridesAppliedFromYaml )
{
  const YAML::Node n = YAML::Load( R"yaml(
type: depth_camera
topic: /depth/points
noise_model:
  focal_length_px: 750.0
  baseline_m: 0.075
  disparity_sigma_px: 0.2
  axial_sigma_0_sq: 0.0009
  angular_noise: 0.005
  pose_fallback:
    sigma_0_sq: 0.05
    k1: 0.003
)yaml" );

  map_bag_ros::integrators::Sensor s;
  map_bag_ros::integrators::loadSensor( n, s );

  const auto *m = cast<mbi::DepthCameraNoiseModel>( s.noise_model );
  ASSERT_NE( m, nullptr );
  EXPECT_FLOAT_EQ( m->focal_length_px, 750.0f );
  EXPECT_FLOAT_EQ( m->baseline_m, 0.075f );
  EXPECT_FLOAT_EQ( m->disparity_sigma_px, 0.2f );
  EXPECT_FLOAT_EQ( m->axial_sigma_0_sq, 0.0009f );
  EXPECT_FLOAT_EQ( m->angular_noise, 0.005f );
  EXPECT_FLOAT_EQ( m->pose_fallback.sigma_0_sq, 0.05f );
  EXPECT_FLOAT_EQ( m->pose_fallback.k1, 0.003f );
}

TEST( LoadSensor, ToFDepthCameraOverridesAppliedFromYaml )
{
  const YAML::Node n = YAML::Load( R"yaml(
type: tof_depth_camera
topic: /tof/points
noise_model:
  axial_sigma_0_sq: 0.0008
  axial_k_lin: 0.002
  axial_k_quad: 0.0001
  angular_noise: 0.004
  pose_fallback:
    sigma_0_sq: 0.06
    k1: 0.004
)yaml" );

  map_bag_ros::integrators::Sensor s;
  map_bag_ros::integrators::loadSensor( n, s );

  const auto *m = cast<mbi::ToFDepthCameraNoiseModel>( s.noise_model );
  ASSERT_NE( m, nullptr );
  EXPECT_FLOAT_EQ( m->axial_sigma_0_sq, 0.0008f );
  EXPECT_FLOAT_EQ( m->axial_k_lin, 0.002f );
  EXPECT_FLOAT_EQ( m->axial_k_quad, 0.0001f );
  EXPECT_FLOAT_EQ( m->angular_noise, 0.004f );
  EXPECT_FLOAT_EQ( m->pose_fallback.sigma_0_sq, 0.06f );
  EXPECT_FLOAT_EQ( m->pose_fallback.k1, 0.004f );
}

TEST( LoadSensor, PartialOverrideKeepsOtherDefaults )
{
  const YAML::Node n = YAML::Load( R"yaml(
type: lidar
topic: /scan
noise_model:
  angular_noise: 0.123
)yaml" );

  map_bag_ros::integrators::Sensor s;
  map_bag_ros::integrators::loadSensor( n, s );

  const auto *m = cast<mbi::LidarNoiseModel>( s.noise_model );
  ASSERT_NE( m, nullptr );
  const mbi::LidarNoiseModel def;
  EXPECT_FLOAT_EQ( m->angular_noise, 0.123f );
  EXPECT_FLOAT_EQ( m->base_variance, def.base_variance );
  EXPECT_FLOAT_EQ( m->range_coefficient, def.range_coefficient );
  EXPECT_FLOAT_EQ( m->pose_fallback.sigma_0_sq, def.pose_fallback.sigma_0_sq );
  EXPECT_FLOAT_EQ( m->pose_fallback.k1, def.pose_fallback.k1 );
}
