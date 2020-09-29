//
// Created by stefan.
//

#include "map_bag/integrators/wavefront/map_operations.hpp"
#include "map_bag/integrators/wavefront/patch_operations.hpp"
#include <map_bag/_internal/defs.hpp>
#include <map_bag/edit/map_bag_writer.hpp>
#include <utility>

namespace map_bag::integrators::wavefront
{

hector_math::ZPlane combinedPlane( const WavefrontMapData &a, const WavefrontMapData &b )
{
  using Eigen::Vector3d;
  double row_squared_sum = 0;
  double row_sum = 0;
  double col_squared_sum = 0;
  double row_col_sum = 0;
  double col_sum = 0;
  long count = 0;
  Vector3d z = Vector3d::Zero();
  for ( const auto &[row, col] : Grid2DIndexIterator( a.patches ) ) {
    const auto &patch = a.patches( row, col );
    if ( !patch )
      continue;
    const float value = patch->origin.z();
    row_squared_sum += row * row;
    row_sum += row;
    col_squared_sum += col * col;
    col_sum += col;
    row_col_sum += row * col;
    ++count;
    z += Vector3d( row * value, col * value, value );
  }
  for ( const auto &[row, col] : Grid2DIndexIterator( b.patches ) ) {
    const auto &patch = b.patches( row, col );
    if ( !patch )
      continue;
    const float value = patch->origin.z();
    Eigen::Index brow = row + b.offset.row - a.offset.row;
    Eigen::Index bcol = col + b.offset.col - a.offset.col;
    row_squared_sum += brow * brow;
    row_sum += brow;
    col_squared_sum += bcol * bcol;
    col_sum += bcol;
    row_col_sum += brow * bcol;
    ++count;
    z += Vector3d( brow * value, bcol * value, value );
  }
  Eigen::Matrix3d X;
  // clang-format off
  X << row_squared_sum, row_col_sum,     row_sum,
       row_col_sum,     col_squared_sum, col_sum,
       row_sum,         col_sum,         count;
  // clang-format on
  hector_math::ZPlane result = {};
  // X carries exact integer index sums, so a single patch or a colinear strip of patches leaves it
  // rank-deficient (determinant 0) and X.inverse() would yield a NaN plane. Fall back to a flat
  // plane at the mean height so the merge check stays finite.
  if ( count < 3 || std::abs( X.determinant() ) < 0.5 ) {
    result.center_plane_z = count > 0 ? static_cast<float>( z( 2 ) / count ) : 0.0f;
    return result;
  }
  Vector3d abc = X.inverse() * z;
  result.gradient_x = static_cast<float>( abc( 0 ) );
  result.gradient_y = static_cast<float>( abc( 1 ) );
  result.center_plane_z = static_cast<float>( abc( 2 ) );
  return result;
}

bool checkMerge( const WavefrontMapData &a, const WavefrontMapData &b, double split_threshold,
                 const Eigen::Index max_size_patches )
{
  const bool possibly_connected = a.offset.row - 1 < b.offset.row + b.patches.rows() &&
                                  a.offset.row + a.patches.rows() >= b.offset.row &&
                                  a.offset.col - 1 < b.offset.col + b.patches.cols() &&
                                  a.offset.col + a.patches.cols() >= b.offset.col;
  if ( !possibly_connected )
    return false;

  // The connection grid spans the union of both maps; its origin is the per-axis minimum offset.
  const Eigen::Index row_offset = std::min( a.offset.row, b.offset.row );
  const Eigen::Index col_offset = std::min( a.offset.col, b.offset.col );
  const Eigen::Index rows =
      std::max( a.offset.row + a.patches.rows(), b.offset.row + b.patches.rows() ) - row_offset;
  const Eigen::Index cols =
      std::max( a.offset.col + a.patches.cols(), b.offset.col + b.patches.cols() ) - col_offset;
  // Reject oversized merges before paying for the plane fit
  if ( rows > max_size_patches || cols > max_size_patches )
    return false;

  // combinedPlane fits in a's local patch coordinates, so the plane must be sampled there while the
  // connection grid is indexed in the union frame.
  const hector_math::ZPlane plane = combinedPlane( a, b );
  Grid2D<ConnectionType> connection_grid( rows, cols );
  connection_grid.fill( ConnectionType::None );

  for ( const auto &[ar, ac] : Grid2DIndexIterator( a.patches ) ) {
    const auto &a_patch = a.patches( ar, ac );
    if ( !a_patch )
      continue;
    const float map_z = plane.getZ( ar, ac );
    const Eigen::Index ur = ar + a.offset.row - row_offset;
    const Eigen::Index uc = ac + a.offset.col - col_offset;
    connection_grid( ur, uc ) = a_patch->isStronglyInMap( map_z, split_threshold )
                                    ? ConnectionType::Strong
                                    : ConnectionType::Weak;
  }
  for ( const auto &[br, bc] : Grid2DIndexIterator( b.patches ) ) {
    const auto &b_patch = b.patches( br, bc );
    if ( !b_patch )
      continue;
    const Eigen::Index a_row = br + b.offset.row - a.offset.row;
    const Eigen::Index a_col = bc + b.offset.col - a.offset.col;
    const float map_z = plane.getZ( a_row, a_col );
    const auto type = b_patch->isStronglyInMap( map_z, split_threshold ) ? ConnectionType::Strong
                                                                         : ConnectionType::Weak;
    const Eigen::Index ur = br + b.offset.row - row_offset;
    const Eigen::Index uc = bc + b.offset.col - col_offset;
    auto &current = connection_grid( ur, uc );
    if ( current != ConnectionType::None && current != type ) {
      // TODO: This should be an overlapping check not that they are both the same
      return false;
    }
    current = type;
  }

  for ( const auto &[r, c] : Grid2DIndexIterator( connection_grid ) ) {
    if ( connection_grid( r, c ) != ConnectionType::Weak )
      continue;
    if ( !anyDirectNeighbour( MapIndex( r, c ), connection_grid,
                              []( ConnectionType t ) { return t == ConnectionType::Strong; } ) ) {
      return false;
    }
  }
  // TODO: Also check that this merge doesn't create large empty areas
  return true;
}

void mergeMaps( WavefrontMapData &a, WavefrontMapData &b, const map_bag::clock::time_point &stamp,
                const WavefrontIntegratorSettings &settings, MapBagWriter &writer )
{
  // By the time maps are merged the integration cycle has already flushed both patch grids into
  // their maps' layers, so the merge operates on the map/layer data: only that carries every layer
  // (elevation, variance and all derived layers), the patches do not. The patch grids are kept in
  // sync afterwards purely so the integrator continues on the combined region.

  const double resolution = a.map->resolution();
  auto &a_writer = writer.getWriterForMap( a.map );

  MapIndex b_low_local( b.offset.row - a.offset.row, b.offset.col - a.offset.col );
  a.ensureCapacity( b_low_local );
  MapIndex b_high_local( b.offset.row + b.patches.rows() - 1 - a.offset.row,
                         b.offset.col + b.patches.cols() - 1 - a.offset.col );
  a.ensureCapacity( b_high_local );

  // Merge b into a: grows a's map to hold b, folds every writable layer from b into a (keep a's known
  // cells, fill a's unknown cells from b; checkMerge() guarantees overlapping known cells are
  // consistent), records the merge and drops b from the bag. The resize and b's placement are derived
  // from the two maps' origins, so no separate resize is needed here. Derived layers recompute from the
  // folded data on commit. a's own resize+change rides its normal update notification; b's removal is
  // announced as a merge so dependents can mirror it. The caller drops b's WavefrontMapData.
  writer.mergeMap( a.map, b.map );

#ifndef NDEBUG
  // mergeMap resized a's map from the two maps' origins; the patch grid was grown above from the
  // same integer patch offsets. The integrator relies on patch (pr,pc) mapping to map cell
  // (pr,pc)*patch_size, so the two must stay in lockstep (origin rounding or max-resolution-factor
  // padding must not have grown the map past the patch grid). Verify here so any future desync
  // fails loudly instead of silently writing later patch flushes to the wrong cells.
  {
    Eigen::Index patch_size = 0;
    for ( const auto &[r, c] : Grid2DIndexIterator( a.patches ) ) {
      if ( a.patches( r, c ) ) {
        patch_size = a.patches( r, c )->cells.rows();
        break;
      }
    }
    assert( patch_size > 0 );
    assert( a_writer.rows() == a.patches.rows() * patch_size &&
            a_writer.cols() == a.patches.cols() * patch_size &&
            "merge map resize desynced from the patch grid" );
  }
#endif

  // Refit the combined plane from the merged elevation (mirrors updateMaps()). The merge froze the
  // target's layer data, but the plane is map metadata (origin z and gradients), which stays editable.
  hector_math::PlaneEstimationResult plane = {};
  plane.gradient_x = a_writer.gradientX();
  plane.gradient_y = a_writer.gradientY();
  plane.center_plane_z = a_writer.origin().z();
  auto &a_elevation_layer = a_writer.getLayer( "elevation" );
  hector_math::fitPlaneXYRobust( std::as_const( a_elevation_layer ).map(), plane, resolution );
  a_writer.setOrigin( { a_writer.origin().x(), a_writer.origin().y(), plane.center_plane_z } );
  a_writer.setGradientX( plane.gradient_x );
  a_writer.setGradientY( plane.gradient_y );

  // Keep the integrator's patch grid consistent with the merged map: empty a slots take b's patch
  // wholesale, overlapping slots absorb b's known cells exactly as the layers did so a later patch
  // flush cannot revert the merged data.
  for ( const auto &[br, bc] : Grid2DIndexIterator( b.patches ) ) {
    auto &b_patch = b.patches( br, bc );
    if ( !b_patch )
      continue;
    auto &a_patch = a.patches( br + b.offset.row - a.offset.row, bc + b.offset.col - a.offset.col );
    if ( !a_patch ) {
      a_patch = std::move( b_patch );
      a_patch->map = a.map;
      continue;
    }
    for ( Eigen::Index col = 0; col < a_patch->cells.cols(); ++col ) {
      for ( Eigen::Index row = 0; row < a_patch->cells.rows(); ++row ) {
        auto &a_cell = a_patch->cells( row, col );
        const auto &b_cell = b_patch->cells( row, col );
        if ( IsUnknownValue( a_cell.ground.value ) && !IsUnknownValue( b_cell.ground.value ) ) {
          a_cell.ground = b_cell.ground;
          ++a_patch->update_count;
        }
        // TODO: This only replaces unknown cells but does not merge known cells. Not sure if relevant but needs looking into
      }
    }
    if ( a_patch->update_count > 0 ) {
      updatePatchStatistics( stamp, *a_patch, settings, resolution );
      updatePatchPlane( *a_patch, resolution );
    }
  }

  // The map, layers and plane were written straight to a's writer and commit with this update, so
  // clear the deferred-flush flags ensureCapacity() raised to avoid resizing the map a second time.
  a.updated = false;
  a.resized = false;
  a.resize_shift = MapIndex( 0, 0 );
  a.last_update_time = stamp;
}

} // namespace map_bag::integrators::wavefront
