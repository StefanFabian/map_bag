//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_WAVEFRONT_PATCH_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_WAVEFRONT_PATCH_HPP

#include "map_bag/integrators/patch.hpp"
#include "map_bag/integrators/wavefront/wavefront_integrator_settings.hpp"
#include <chrono>
#include <cmath>

namespace map_bag::integrators::wavefront
{

struct TraversabilityMatrix {
  enum Side : int {

    Left = 0,  // Y / Col - negative
    Right = 1, // Y / Col - positive
    Top = 2,   // X / Row - negative
    Bottom = 3 // X / Row - positive
  };

  // From x-negative to x-positive, x-negative to y-positive, etc.
  Eigen::Matrix<bool, 4, 4> matrix = Eigen::Matrix<bool, 4, 4>::Constant( false );
  float traversable_min = std::numeric_limits<float>::max();
  float traversable_max = std::numeric_limits<float>::lowest();

  void setTraversable( int from, int to, bool traversable )
  {
    matrix( from, to ) = traversable;
    matrix( to, from ) = traversable;
  }

  bool isTraversable( int from, int to ) const { return matrix( from, to ); }

  bool hasConnections( int side ) const
  {
    for ( int i = 0; i < 4; ++i ) {
      if ( matrix( side, i ) )
        return true;
    }
    return false;
  }

  bool valid() const { return traversable_min <= traversable_max; }

  bool any() const
  {
    for ( int i = 0; i < 4; ++i ) {
      for ( int j = i + 1; j < 4; ++j ) {
        if ( matrix( i, j ) )
          return true;
      }
    }
    return false;
  }
};

//! Set of TraversabilityMatrix::Side values.
using SideMask = uint8_t;

constexpr SideMask sideBit( int side ) { return static_cast<SideMask>( 1 << side ); }

//! The side of the neighbouring patch that faces the given side of a patch.
constexpr int oppositeSide( int side ) { return side ^ 1; }

//! The index of the patch adjoining the given side.
inline MapIndex neighbourIndex( const MapIndex &index, int side )
{
  switch ( side ) {
  case TraversabilityMatrix::Left:
    return { index.row, index.col - 1 };
  case TraversabilityMatrix::Right:
    return { index.row, index.col + 1 };
  case TraversabilityMatrix::Top:
    return { index.row - 1, index.col };
  default:
    return { index.row + 1, index.col };
  }
}

//! The side of the patch at index that faces the patch at neighbour. Only meaningful for the four
//! direct neighbours of index.
inline int sideTowards( const MapIndex &index, const MapIndex &neighbour )
{
  if ( index.row == neighbour.row )
    return neighbour.col > index.col ? TraversabilityMatrix::Right : TraversabilityMatrix::Left;
  return neighbour.row > index.row ? TraversabilityMatrix::Bottom : TraversabilityMatrix::Top;
}

struct WavefrontPatch : public Patch {
  using SharedPtr = std::shared_ptr<WavefrontPatch>;
  using ConstSharedPtr = std::shared_ptr<const WavefrontPatch>;

  constexpr static float INITIAL_CEILING_LOG_ODDS = 0.00f;

  struct CoarseCell {
    float max = map_bag::UnknownValue;
    float min = map_bag::UnknownValue;
    bool traversable = false;
  };

  Grid2D<CoarseCell> coarse_cells;

  TraversabilityMatrix traversability;
  float percentage_known = 0;
  float min = std::numeric_limits<float>::max();
  float max = std::numeric_limits<float>::lowest();
  bool plane_valid = false;
  float ceiling_log_odds = INITIAL_CEILING_LOG_ODDS;
  int update_count = 0;
  bool updated_in_current_scan = false;
  map_bag::clock::time_point last_update;

  float ceilingProbability() const { return 1.0f / ( 1.0f + std::exp( -ceiling_log_odds ) ); }

  bool isConnectedTo( const WavefrontPatch &other, const WavefrontIntegratorSettings &settings ) const;

  bool canCreateNewMap() const
  {
    return plane_valid && percentage_known > 0.75f && traversability.any() &&
           ceiling_log_odds < INITIAL_CEILING_LOG_ODDS;
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

//! Owning dense copy of the per-coarse-cell maximum elevation. See extractElevation.
inline hector_math::GridMapf extractCoarseMax( const Grid2D<WavefrontPatch::CoarseCell> &cells )
{
  return detail::cellFieldView<WavefrontPatch::CoarseCell, &WavefrontPatch::CoarseCell::max>( cells );
}

//! Owning dense copy of the per-coarse-cell minimum elevation. See extractElevation.
inline hector_math::GridMapf extractCoarseMin( const Grid2D<WavefrontPatch::CoarseCell> &cells )
{
  return detail::cellFieldView<WavefrontPatch::CoarseCell, &WavefrontPatch::CoarseCell::min>( cells );
}

//! Owning copy of the per-coarse-cell traversability, encoded as 1 (traversable), 0 (not
//! traversable) and UnknownValue for coarse cells without a known elevation. See extractElevation.
inline hector_math::GridMapf extractCoarseTraversable( const Grid2D<WavefrontPatch::CoarseCell> &cells )
{
  hector_math::GridMapf result( cells.rows(), cells.cols() );
  for ( Eigen::Index col = 0; col < cells.cols(); ++col ) {
    for ( Eigen::Index row = 0; row < cells.rows(); ++row ) {
      const auto &cell = cells( row, col );
      result( row, col ) =
          IsKnownValue( cell.max ) ? ( cell.traversable ? 1.0f : 0.0f ) : UnknownValue;
    }
  }
  return result;
}

} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_WAVEFRONT_PATCH_HPP
