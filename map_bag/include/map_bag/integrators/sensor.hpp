//
// Created by Stefan Fabian on 19.10.23.
//

#ifndef MAP_BAG_SENSOR_H
#define MAP_BAG_SENSOR_H

#include <cmath>
#include <hector_math/types/pose.h>
#include <map_bag/integrators/noise_models/depth_camera_noise_model.hpp>
#include <map_bag/integrators/noise_models/lidar_noise_model.hpp>
#include <map_bag/integrators/noise_models/tof_depth_camera_noise_model.hpp>

namespace map_bag
{
namespace integrators
{
enum class SensorType { INVALID, LIDAR, DEPTH_CAMERA, TOF_DEPTH_CAMERA };

std::string to_string( SensorType type );
SensorType sensor_type_from_string( const std::string &type );

//! Returns true for any point-cloud-producing sensor class.
inline bool isPointCloudSensor( SensorType type )
{
  return type == SensorType::LIDAR || type == SensorType::DEPTH_CAMERA ||
         type == SensorType::TOF_DEPTH_CAMERA;
}

struct Sensor {
  //! Human-readable identifier, populated from the sensor's key in the config. Used to
  //! distinguish sensors in visualization/debugging; not required for integration.
  std::string name;
  SensorType type = SensorType::INVALID;
  hector_math::Posed pose = hector_math::Posed::Identity();
  Eigen::Matrix<double, 6, 6> pose_covariance = Eigen::Matrix<double, 6, 6>::Zero();
  std::shared_ptr<const SensorNoiseModel> noise_model = std::make_shared<LidarNoiseModel>();
  /// The minimum distance to the sensor before being filtered.
  float min_distance_to_sensor = 0.1;
  /// The maximum distance to the sensor before being filtered.
  float max_distance_to_sensor = 10.0;
  float horizontal_fov_min = 0.0f;
  float horizontal_fov_max = 2 * M_PI;
  float vertical_fov_min = -7.0f * M_PI / 180.0f;
  float vertical_fov_max = 52.0f * M_PI / 180.0f;
  //! Cached solid angle of the FOV (steradians), used for clearing.
  //! Derived from the FOV bounds via updateFovSolidAngle(); call that after changing them.
  float fov_solid_angle = 5.717f;
  int points_per_scan = 20000;
  /// Frame the sensor pose is expressed in. Must equal the map bag frame at the
  /// point the sensor reaches a concrete integrator; TF-aware wrappers transform
  /// the sensor into the map frame before calling.
  std::string frame_id;

  //! Recomputes the cached fov_solid_angle from the FOV bounds (all in radians).
  //! Ω = (h_max - h_min) * (sin(v_max) - sin(v_min)).
  void updateFovSolidAngle()
  {
    assert( horizontal_fov_max > horizontal_fov_min );
    assert( vertical_fov_max > vertical_fov_min );
    fov_solid_angle = ( horizontal_fov_max - horizontal_fov_min ) *
                      ( std::sin( vertical_fov_max ) - std::sin( vertical_fov_min ) );
  }

  //! Rotation re-expressing a point from the sensor's native local frame into the FOV reference
  //! frame (x = forward, y = left, z = up) in which the horizontal/vertical FOV bounds are defined.
  //! Identity for body-frame sensors (lidar). Depth/ToF cameras deliver data in the REP-103 optical
  //! frame (x = right, y = down, z = forward), so their points are rotated by the optical->body
  //! rotation before the azimuth/elevation test. This mirrors the optical convention the depth/ToF
  //! noise models already use (axial = local z).
  Eigen::Matrix3d fovFrameRotation() const
  {
    if ( type == SensorType::DEPTH_CAMERA || type == SensorType::TOF_DEPTH_CAMERA ) {
      Eigen::Matrix3d r;
      r << 0, 0, 1, // body_x =  optical_z (forward)
          -1, 0, 0, // body_y = -optical_x (left)
          0, -1, 0; // body_z = -optical_y (up)
      return r;
    }
    return Eigen::Matrix3d::Identity();
  }

  //! True if the world-frame point lies within the sensor's angular FOV (horizontal azimuth and
  //! vertical elevation) given the sensor pose.
  bool isInFieldOfView( const Eigen::Vector3d &world_point ) const
  {
    const Eigen::Vector3d local = fovFrameRotation() * ( pose.inverse() * world_point );
    const double elevation = std::atan2( local.z(), local.head<2>().norm() );
    if ( elevation < vertical_fov_min || elevation > vertical_fov_max )
      return false;
    // Wrap-safe azimuth membership: |wrapToPi(azimuth - center)| <= half-width. A half-width >= π
    // covers the whole circle (default 360° lidar), so skip the azimuth trig entirely.
    const double half_width = 0.5 * ( horizontal_fov_max - horizontal_fov_min );
    if ( half_width - 1E-6 >= M_PI )
      return true;
    const double azimuth = std::atan2( local.y(), local.x() );
    const double center = 0.5 * ( horizontal_fov_min + horizontal_fov_max );
    return std::abs( std::remainder( azimuth - center, 2.0 * M_PI ) ) <= half_width;
  }

  //! Fast path: world-frame z variance of a single point measurement.
  float computeVerticalVariance( const Eigen::Vector3f &point, float resolution ) const
  {
    return noise_model->computeVerticalVariance( pose.translation().cast<float>(),
                                                 pose.rotation().cast<float>(), point,
                                                 pose_covariance, resolution );
  }

  //! 2x2 covariance of a single point measurement projected onto the world xy-plane.
  Eigen::Matrix2f computeHorizontalCovariance( const Eigen::Vector3f &point ) const
  {
    return noise_model->computeHorizontalCovariance(
        pose.translation().cast<float>(), pose.rotation().cast<float>(), point, pose_covariance );
  }

  //! Full covariance: vertical variance and horizontal 2x2 covariance.
  MeasurementCovariance computeFullCovariance( const Eigen::Vector3f &point, float resolution ) const
  {
    return noise_model->computeFullCovariance( pose.translation().cast<float>(),
                                               pose.rotation().cast<float>(), point,
                                               pose_covariance, resolution );
  }
};

Sensor operator*( const Eigen::Isometry3d &tansform, const Sensor &sensor );

} // namespace integrators
} // namespace map_bag

#endif // MAP_BAG_SENSOR_H
