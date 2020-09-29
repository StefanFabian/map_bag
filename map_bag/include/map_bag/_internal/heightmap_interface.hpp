//
// Created by stefan on 07.09.24.
//

#ifndef MAP_BAG_HEIGHTMAP_INTERFACE_HPP
#define MAP_BAG_HEIGHTMAP_INTERFACE_HPP

#include "map_bag/_internal/defs.hpp"
#include <chrono>
#include <hector_math/types.h>

namespace map_bag
{

class HeightmapRef
{
public:
  MAP_BAG_PTR_DEFINITIONS( HeightmapRef );

  virtual ~HeightmapRef() = default;

  virtual Eigen::Ref<const hector_math::GridMap<float>> elevation() const = 0;

  virtual hector_math::Vector2d origin2D() const = 0;

  virtual std::string frame() const = 0;

  virtual double resolution() const = 0;

  //! Timestamp. A value of the epoch (time_point()) indicates an invalid value.
  virtual map_bag::clock::time_point timestamp() const = 0;
};

class Heightmap : public HeightmapRef
{
public:
  MAP_BAG_PTR_DEFINITIONS( Heightmap );
  using time_point = map_bag::clock::time_point;

  Heightmap( const hector_math::GridMap<float> &map, double resolution,
             const hector_math::Vector2d &origin, std::string frame,
             time_point timestamp = time_point() )
      : map_( map ), origin_( origin ), frame_( std::move( frame ) ), timestamp_( timestamp ),
        resolution_( resolution )
  {
  }

  Eigen::Ref<hector_math::GridMap<float>> map() { return map_; }

  Eigen::Ref<const hector_math::GridMap<float>> elevation() const override { return map_; }

  hector_math::Vector2d &origin() { return origin_; }

  hector_math::Vector2d origin2D() const override { return origin_; }

  std::string frame() const override { return frame_; }

  double resolution() const override { return resolution_; }

  time_point timestamp() const override { return timestamp_; }

protected:
  hector_math::GridMap<float> map_;
  hector_math::Vector2d origin_;
  std::string frame_;
  time_point timestamp_;
  double resolution_;
};
} // namespace map_bag

#endif // MAP_BAG_HEIGHTMAP_INTERFACE_HPP
