//
// Created by stefan on 21.02.25.
//

#include "map_bag/integrators/sensor.hpp"

namespace map_bag::integrators
{
namespace
{

Eigen::Matrix3d skewSymmetric( const Eigen::Vector3d &v )
{
  Eigen::Matrix3d skew;
  skew << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return skew;
}

Eigen::Matrix<double, 6, 6> adjointMatrix( const Eigen::Isometry3d &transform )
{
  Eigen::Matrix<double, 6, 6> adjoint = Eigen::Matrix<double, 6, 6>::Zero();
  const Eigen::Matrix3d &R = transform.linear();
  const Eigen::Matrix3d t_hat = skewSymmetric( transform.translation() );

  adjoint.topLeftCorner<3, 3>() = R;
  adjoint.topRightCorner<3, 3>() = t_hat * R;
  adjoint.bottomRightCorner<3, 3>() = R;
  return adjoint;
}

} // namespace

std::string to_string( SensorType type )
{
  switch ( type ) {
  case SensorType::LIDAR:
    return "LIDAR";
  case SensorType::DEPTH_CAMERA:
    return "DEPTH_CAMERA";
  case SensorType::TOF_DEPTH_CAMERA:
    return "TOF_DEPTH_CAMERA";
  default:
    return "INVALID";
  }
}

SensorType sensor_type_from_string( const std::string &type )
{
  if ( type == "LIDAR" || type == "lidar" ) {
    return SensorType::LIDAR;
  } else if ( type == "DEPTH_CAMERA" || type == "depth_camera" ) {
    return SensorType::DEPTH_CAMERA;
  } else if ( type == "TOF_DEPTH_CAMERA" || type == "tof_depth_camera" || type == "TOF" ||
              type == "tof" ) {
    return SensorType::TOF_DEPTH_CAMERA;
  } else {
    return SensorType::INVALID;
  }
}

Sensor operator*( const Eigen::Isometry3d &tansform, const Sensor &sensor )
{
  Sensor result = sensor;
  result.pose = tansform * sensor.pose;
  const Eigen::Matrix<double, 6, 6> adjoint = adjointMatrix( tansform );
  result.pose_covariance = adjoint * sensor.pose_covariance * adjoint.transpose();
  return result;
}
} // namespace map_bag::integrators
