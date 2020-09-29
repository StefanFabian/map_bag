//
// Created by Stefan Fabian on 09.02.24.
//

#ifndef MAP_BAG_MATH_POINTCLOUD_PROCESSING_HPP
#define MAP_BAG_MATH_POINTCLOUD_PROCESSING_HPP

#include "map_bag/map_bag.hpp"

#include <Eigen/Core>
#include <hector_math/math/operations.h>
#include <hector_math/types.h>

namespace map_bag
{

struct Bounds {
  hector_math::Vector3d min;
  hector_math::Vector3d max;
};

//! Computes the axis aligned bounds of a point cloud.
inline Bounds computeBounds( const Eigen::Matrix3Xf &cloud )
{
  Bounds bounds;
  bounds.min = hector_math::Vector3d::Constant( std::numeric_limits<double>::max() );
  bounds.max = hector_math::Vector3d::Constant( -std::numeric_limits<double>::max() );
  for ( Eigen::Index col = 0; col < cloud.cols(); ++col ) {
    const auto &point = cloud.col( col );
    bounds.min.y() = std::min<double>( bounds.min.y(), point.y() );
    bounds.min.x() = std::min<double>( bounds.min.x(), point.x() );
    bounds.min.z() = std::min<double>( bounds.min.z(), point.z() );
    bounds.max.x() = std::max<double>( bounds.max.x(), point.x() );
    bounds.max.y() = std::max<double>( bounds.max.y(), point.y() );
    bounds.max.z() = std::max<double>( bounds.max.z(), point.z() );
  }
  return bounds;
}

} // namespace map_bag

#endif // MAP_BAG_MATH_POINTCLOUD_PROCESSING_HPP
