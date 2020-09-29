#include "map_bag/integrators/wavefront/wavefront_patch.hpp"
#include <cassert>

namespace map_bag::integrators::wavefront
{
namespace
{
//! The i-th coarse cell along the given patch border. i runs over rows for Left/Right and over
//! columns for Top/Bottom, so the same i addresses the cells facing each other across a shared edge.
const WavefrontPatch::CoarseCell &borderCell( const WavefrontPatch &patch, int side, Eigen::Index i )
{
  switch ( side ) {
  case TraversabilityMatrix::Left:
    return patch.coarse_cells( i, 0 );
  case TraversabilityMatrix::Right:
    return patch.coarse_cells( i, patch.coarse_cells.cols() - 1 );
  case TraversabilityMatrix::Top:
    return patch.coarse_cells( 0, i );
  default:
    return patch.coarse_cells( patch.coarse_cells.rows() - 1, i );
  }
}
} // namespace

bool WavefrontPatch::isConnectedTo( const WavefrontPatch &other,
                                    const WavefrontIntegratorSettings &settings ) const
{
  // The step between the two patches has to be crossable by the same margin that decides whether
  // the coarse cells inside a patch are traversable, see updatePatchStatistics.
  const float threshold = settings.traversable_height_threshold;
  Eigen::Index row_diff = index.row - other.index.row;
  Eigen::Index col_diff = index.col - other.index.col;
  if ( percentage_known < 0.3f )
    return false;
  if ( std::abs( row_diff ) + std::abs( col_diff ) != 1 ) {
    return false;
  }
  if ( other.min > max + threshold || other.max < min - threshold ) {
    return false;
  }
  const int side = sideTowards( index, other.index );
  if ( !traversability.hasConnections( side ) )
    return false;

  // The patches connect only where their surfaces actually meet, so compare the coarse cells along
  // the shared border instead of the patch-wide traversable height range: a patch spanning a large
  // height range (e.g. a ramp) would otherwise overlap almost any neighbour.
  assert( coarse_cells.rows() == other.coarse_cells.rows() &&
          coarse_cells.cols() == other.coarse_cells.cols() );
  const Eigen::Index count = side == TraversabilityMatrix::Left || side == TraversabilityMatrix::Right
                                 ? coarse_cells.rows()
                                 : coarse_cells.cols();
  for ( Eigen::Index i = 0; i < count; ++i ) {
    // Only where this patch is traversable can it be left towards the other patch. What is on the
    // other side does not have to be traversable itself, it only has to be at a reachable height.
    const CoarseCell &own = borderCell( *this, side, i );
    if ( !own.traversable )
      continue;
    const CoarseCell &neighbour = borderCell( other, oppositeSide( side ), i );
    if ( map_bag::IsUnknownValue( neighbour.max ) )
      continue;
    if ( own.min <= neighbour.max + threshold && neighbour.min <= own.max + threshold )
      return true;
  }
  return false;
}
} // namespace map_bag::integrators::wavefront
