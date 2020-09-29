#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_MAP_OPERATIONS_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_MAP_OPERATIONS_HPP

#include "map_bag/integrators/wavefront/wavefront_integrator.hpp"
#include <hector_math/map_operations/fit_plane.h>

namespace map_bag::integrators::wavefront
{

hector_math::ZPlane combinedPlane( const WavefrontMapData &a, const WavefrontMapData &b );

bool checkMerge( const WavefrontMapData &a, const WavefrontMapData &b, double split_threshold,
                 const Eigen::Index max_size_patches );

void mergeMaps( WavefrontMapData &a, WavefrontMapData &b, const map_bag::clock::time_point &stamp,
                const WavefrontIntegratorSettings &settings, MapBagWriter &writer );

template<typename T, typename Fn>
bool anyDirectNeighbour( const MapIndex &index, const Grid2D<T> &grid, Fn &&fn )
{
  if ( 0 <= index.row && index.row < grid.rows() ) {
    if ( 0 <= index.col - 1 && index.col - 1 < grid.cols() ) {
      if ( fn( grid( index.row, index.col - 1 ) ) )
        return true;
    }
    if ( 0 <= index.col + 1 && index.col + 1 < grid.cols() ) {
      if ( fn( grid( index.row, index.col + 1 ) ) )
        return true;
    }
  }
  if ( 0 <= index.col && index.col < grid.cols() ) {
    if ( 0 <= index.row - 1 && index.row - 1 < grid.rows() ) {
      if ( fn( grid( index.row - 1, index.col ) ) )
        return true;
    }
    if ( 0 <= index.row + 1 && index.row + 1 < grid.rows() ) {
      if ( fn( grid( index.row + 1, index.col ) ) )
        return true;
    }
  }
  return false;
}

} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_MAP_OPERATIONS_HPP
