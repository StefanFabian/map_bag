//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_DYNAMIC_PATCH_GRID_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_DYNAMIC_PATCH_GRID_HPP

#include "map_bag/integrators/wavefront/map_patch.hpp"
#include "map_bag/math/grid_2d.hpp"
#include <cassert>
#include <chrono>

namespace map_bag::integrators::wavefront
{

struct WavefrontMapData {
  map_bag::Map::SharedPtr map;
  Grid2D<MapPatch::SharedPtr> patches;
  MapIndex offset;
  MapIndex resize_shift;
  bool updated = false;
  bool resized = false;
  map_bag::clock::time_point last_update_time;

  void ensureCapacity( MapIndex &index )
  {
    if ( index.row >= 0 && index.col >= 0 && index.row < patches.rows() && index.col < patches.cols() )
      return;

    Eigen::Index r_grow_low = std::max<Eigen::Index>( 0, -index.row );
    Eigen::Index r_grow_high = std::max<Eigen::Index>( 0, index.row - patches.rows() + 1 );
    Eigen::Index c_grow_low = std::max<Eigen::Index>( 0, -index.col );
    Eigen::Index c_grow_high = std::max<Eigen::Index>( 0, index.col - patches.cols() + 1 );

    patches.resize( patches.rows() + r_grow_low + r_grow_high,
                    patches.cols() + c_grow_low + c_grow_high, r_grow_low, c_grow_low, nullptr );

    offset.row -= r_grow_low;
    offset.col -= c_grow_low;
    resize_shift.row -= r_grow_low;
    resize_shift.col -= c_grow_low;
    index.row += r_grow_low;
    index.col += c_grow_low;
    resized = true;
  }

  MapPatch::SharedPtr getPatch( const MapIndex &global_index ) const
  {
    MapIndex local_index( global_index.row - offset.row, global_index.col - offset.col );
    if ( local_index.row < 0 || local_index.col < 0 || local_index.row >= patches.rows() ||
         local_index.col >= patches.cols() ) {
      return nullptr;
    }
    return patches( local_index.row, local_index.col );
  }
};

} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_DYNAMIC_PATCH_GRID_HPP
