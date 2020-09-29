//
// Created by stefan on 31.01.25.
//

#ifndef MAP_BAG_POINT_CLOUD_HPP
#define MAP_BAG_POINT_CLOUD_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <chrono>

namespace map_bag
{

struct PointCloud {
  Eigen::Vector<bool, Eigen::Dynamic> valid;
  Eigen::Matrix3Xf xyz;
  Eigen::Matrix3Xf normal;

  struct Header {
    std::chrono::system_clock::time_point stamp;
    std::string frame;
  };

  Header header;
};

inline PointCloud operator*( const Eigen::Isometry3f &transform, const PointCloud &cloud )
{
  PointCloud result;
  result.valid = cloud.valid;
  result.xyz = transform * cloud.xyz;
  result.normal = transform.linear() * cloud.normal;
  result.header = cloud.header;
  return result;
}

inline PointCloud operator*( const Eigen::Isometry3d &transform, const PointCloud &cloud )
{
  return transform.cast<float>() * cloud;
}
} // namespace map_bag

#endif // MAP_BAG_POINT_CLOUD_HPP
