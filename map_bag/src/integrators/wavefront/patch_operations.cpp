//
// Created by stefan.
//

#include "map_bag/integrators/wavefront/patch_operations.hpp"
#include <algorithm>
#include <array>
#include <hector_math/containers/bounded_vector.h>
#include <hector_math/map_operations/fit_plane.h>
#include <map_bag/math/operations.hpp>

namespace map_bag::integrators::wavefront
{

bool updateElevationMeasurement( Measurement &val, const Measurement &measurement,
                                 const WavefrontIntegratorSettings &settings )
{
  const float diff = measurement.value - val.value;
  // One-sided Mahalanobis distance gate rejection
  // TODO: Test with innovation variance with a limit on the max trusted variance.
  const float gate_scale = settings.kalman_gate_std_devs * settings.kalman_gate_std_devs;
  const float gate = gate_scale * val.variance;
  const float diff_squared = diff * diff;
  if ( diff_squared < gate ) {
    const float K = val.variance / ( val.variance + measurement.variance );
    val.value += K * diff;
    val.variance = ( 1.0f - K ) * val.variance;
    return true;
  } else if ( diff > 0 && diff_squared > gate_scale * measurement.variance ) {
    // Current measurement is higher and unlikely to be consistent with existing value.
    // => Replace value
    val = measurement;
    return true;
  }
  return false;
}

namespace
{
//! Transfer one cell of source's max (and optionally min) into target. Returns true when the
//! cell was merged. `target_min_cell` is nullptr for map targets that carry no per-cell min.
bool mergeCell( Measurement &target, float *target_min_cell, Measurement &source, float &source_min,
                float upper_limit, float lower_limit, const WavefrontIntegratorSettings &settings )
{
  if ( source_min > upper_limit )
    return false;
  if ( !map_bag::IsKnownValue( target.value ) ) {
    // TODO: If there is no target value, we can't really know if this should be merged
    // This could maybe be improved with a sparser resolution check grid or some other check
    return false;
  }

  // Per-cell vertical-gap gate: cells whose values are further apart than the freespace
  // threshold belong to different surfaces. Without this gate updateElevationMeasurement's
  // replace-high branch would lift the target's surface onto the source's level.
  if ( std::abs( source.value - target.value ) > settings.freespace_merge_threshold )
    return false;

  // Absorb source max into target, clamped to target's patch-level upper limit.
  updateElevationMeasurement( target, source, settings );

  if ( target_min_cell ) {
    const float source_min_clamped = std::max( source_min, lower_limit );
    if ( map_bag::IsUnknownValue( *target_min_cell ) || source_min_clamped < *target_min_cell )
      *target_min_cell = source_min_clamped;
    if ( *target_min_cell > target.value )
      *target_min_cell = target.value;
  }

  if ( source.value <= upper_limit ) {
    // Fully absorbed - clear source cell.
    source = {};
    source_min = map_bag::UnknownValue;
  } else {
    // Source max above clamp - shrink source range to start above the absorbed region.
    source_min = upper_limit;
  }
  return true;
}
} // namespace

bool mergePatch( WavefrontPatch &target, CandidatePatch &source, double resolution,
                 const WavefrontIntegratorSettings &settings )
{
  assert( target.cells.rows() == source.cells.rows() && target.cells.cols() == source.cells.cols() );
  const Eigen::Index N = target.cells.rows();
  const float max_plane_offset = std::abs( target.gradient_x ) * ( N - 1 ) / 2.0f * resolution +
                                 std::abs( target.gradient_y ) * ( N - 1 ) / 2.0f * resolution;
  // Quick check to skip merge when definitely no overlap
  if ( source.max < target.max - settings.patch_max_height - max_plane_offset ||
       source.min > target.min + settings.patch_max_height + max_plane_offset )
    return false;
  const double half = ( N - 1 ) / 2.0;
  bool merged = false;

  iterateGrid2D( source.cells, [&]( Eigen::Index row, Eigen::Index col ) {
    Patch::Cell &source_cell = source.cells( row, col );
    if ( map_bag::IsUnknownValue( source_cell.ground.value ) )
      return;
    Patch::Cell &target_cell = target.cells( row, col );
    if ( map_bag::IsUnknownValue( target_cell.ground.value ) ) {
      auto &coarse_cell = target.coarse_cells( row / settings.coarse_resolution_factor,
                                               col / settings.coarse_resolution_factor );
      float lower_limit = map_bag::IsUnknownValue( coarse_cell.max ) ? target.min : coarse_cell.max;
      if ( source_cell.ground.value > lower_limit + settings.freespace_merge_threshold ) {
        return; // Don't merge just anything.
      }
      target_cell.ground.value = source_cell.ground.value;
      target_cell.ground.variance = source_cell.ground.variance;
      ++target.update_count;
      merged = true;
      return;
    }
    if ( source_cell.ground.value < target_cell.ground.value )
      return;
    if ( source.min_data( row, col ) > target_cell.ground.value + settings.freespace_merge_threshold )
      return;
    // Cell was known, source is higher, and not high enough to be considered a separate surface.
    target_cell.ground = source_cell.ground;
    ++target.update_count;
    merged = true;
  } );
  return merged;
}

void updatePatchStatistics( const map_bag::clock::time_point &stamp, WavefrontPatch &patch,
                            const WavefrontIntegratorSettings &settings, double resolution )
{
  patch.update_count = 0;
  assert( patch.cells.rows() == patch.cells.cols() );
  assert( patch.coarse_cells.rows() == patch.coarse_cells.cols() );
  patch.last_update = stamp;
  const Eigen::Index cells = patch.cells.rows() / patch.coarse_cells.rows();
  const Eigen::Index coarse_rows = patch.coarse_cells.rows();
  const Eigen::Index coarse_cols = patch.coarse_cells.cols();

  struct DSU {
    std::vector<int> parent;

    DSU( int n ) : parent( n, -1 ) { }

    int find( int x )
    {
      if ( parent[x] < 0 )
        return x;
      return parent[x] = find( parent[x] );
    }

    void merge( int a, int b )
    {
      a = find( a );
      b = find( b );
      if ( a == b )
        return;
      if ( parent[a] > parent[b] )
        std::swap( a, b );
      parent[a] += parent[b];
      parent[b] = a;
    }
  } dsu( coarse_rows * coarse_cols );

  // Traversable coarse cells lying on each patch edge. Resolved to component roots only after all
  // merges are done. The sides must not participate in the union-find themselves: merging every
  // edge cell into a shared side node would connect cells that are not adjacent, so two disjoint
  // regions each touching the top edge would report the patch as passable from left to right.
  std::array<std::vector<int>, 4> side_cells;
  float min = std::numeric_limits<float>::max();
  float max = std::numeric_limits<float>::lowest();
  int total_known_count = 0;

  // Compute coarse grids (max and min).
  for ( Eigen::Index col = 0; col < coarse_cols; ++col ) {
    for ( Eigen::Index row = 0; row < coarse_rows; ++row ) {
      float local_max = std::numeric_limits<float>::lowest();
      float local_min = std::numeric_limits<float>::max();
      Eigen::Index row_start = cells * row;
      Eigen::Index col_start = cells * col;
      Eigen::Index row_end = std::min( row_start + cells, patch.cells.rows() );
      Eigen::Index col_end = std::min( col_start + cells, patch.cells.cols() );
      int count_known = 0;
      for ( Eigen::Index y = col_start; y < col_end; ++y ) {
        for ( Eigen::Index x = row_start; x < row_end; ++x ) {
          const float &value = patch.cells( x, y ).ground.value;
          if ( !map_bag::IsKnownValue( value ) )
            continue;
          ++count_known;
          local_max = std::max( local_max, value );
          local_min = std::min( local_min, value );
        }
      }
      auto &coarse_cell = patch.coarse_cells( row, col );
      if ( count_known == 0 ) {
        coarse_cell.max = map_bag::UnknownValue;
        coarse_cell.min = map_bag::UnknownValue;
        coarse_cell.traversable = false;
        continue;
      }
      coarse_cell.max = local_max;
      max = std::max( max, local_max );
      coarse_cell.min = local_min;
      min = std::min( min, local_min );
      coarse_cell.traversable = ( local_max - local_min ) < settings.traversable_height_threshold;
      ++total_known_count;
    }
  }
  patch.min = min;
  patch.max = max;
  patch.percentage_known = static_cast<float>( total_known_count ) / ( coarse_rows * coarse_cols );

  if ( patch.percentage_known < 0.3f ) {
    patch.traversability = TraversabilityMatrix();
    return;
  }
  float traversable_min = std::numeric_limits<float>::max();
  float traversable_max = std::numeric_limits<float>::lowest();
  for ( Eigen::Index col = 0; col < coarse_cols; ++col ) {
    for ( Eigen::Index row = 0; row < coarse_rows; ++row ) {
      auto &coarse_cell = patch.coarse_cells( row, col );
      if ( !coarse_cell.traversable )
        continue;
      float max_diff = 0;
      for ( Eigen::Index k = -1; k <= 1; ++k ) {
        for ( Eigen::Index l = -1; l <= 1; ++l ) {
          if ( k == 0 && l == 0 )
            continue;
          if ( row + k < 0 || row + k >= coarse_rows || col + l < 0 || col + l >= coarse_cols )
            continue;
          auto &neighbor_cell = patch.coarse_cells( row + k, col + l );
          if ( map_bag::IsUnknownValue( neighbor_cell.max ) )
            continue;
          max_diff = std::max( max_diff, std::abs( coarse_cell.max - neighbor_cell.max ) );
        }
      }
      coarse_cell.traversable = max_diff < settings.traversable_height_threshold;
      if ( !coarse_cell.traversable )
        continue;
      traversable_min = std::min( traversable_min, coarse_cell.max );
      traversable_max = std::max( traversable_max, coarse_cell.max );

      int id = col * coarse_rows + row;
      if ( row > 0 ) {
        const auto &neighbor = patch.coarse_cells( row - 1, col );
        if ( neighbor.traversable )
          dsu.merge( id, id - 1 );
      }
      if ( col > 0 ) {
        const auto &neighbor = patch.coarse_cells( row, col - 1 );
        if ( neighbor.traversable )
          dsu.merge( id, id - coarse_rows );
      }
      if ( col == 0 )
        side_cells[TraversabilityMatrix::Left].push_back( id );
      if ( col == coarse_cols - 1 )
        side_cells[TraversabilityMatrix::Right].push_back( id );
      if ( row == 0 )
        side_cells[TraversabilityMatrix::Top].push_back( id );
      if ( row == coarse_rows - 1 )
        side_cells[TraversabilityMatrix::Bottom].push_back( id );
    }
  }
  patch.traversability.traversable_min = traversable_min;
  patch.traversability.traversable_max = traversable_max;

  // A side is passable to another side if both are reached by the same connected component.
  std::array<std::vector<int>, 4> side_roots;
  for ( int side = 0; side < 4; ++side ) {
    auto &roots = side_roots[side];
    roots.reserve( side_cells[side].size() );
    for ( int id : side_cells[side] ) roots.push_back( dsu.find( id ) );
    std::sort( roots.begin(), roots.end() );
    roots.erase( std::unique( roots.begin(), roots.end() ), roots.end() );
  }
  const auto share_component = []( const std::vector<int> &a, const std::vector<int> &b ) {
    size_t i = 0, j = 0;
    while ( i < a.size() && j < b.size() ) {
      if ( a[i] == b[j] )
        return true;
      if ( a[i] < b[j] )
        ++i;
      else
        ++j;
    }
    return false;
  };
  for ( int i = 0; i < 4; ++i ) {
    for ( int j = i + 1; j < 4; ++j ) {
      patch.traversability.setTraversable( i, j, share_component( side_roots[i], side_roots[j] ) );
    }
  }
}

void updatePatchPlane( WavefrontPatch &patch, double resolution )
{
  if ( std::abs( patch.max - patch.min ) < 0.05f ) {
    patch.gradient_x = 0.0f;
    patch.gradient_y = 0.0f;
    patch.origin.z() = patch.min;
    patch.plane_valid = patch.percentage_known > 0.3f;
    return;
  }

  hector_math::PlaneEstimationResult plane;
  const hector_math::GridMapf patch_data = extractElevation( patch.cells );
  if ( hector_math::fitPlaneXYRobust( patch_data, plane, resolution ) &&
       plane.percentage_known > 0.25f ) {
    patch.gradient_x = plane.gradient_x;
    patch.gradient_y = plane.gradient_y;
    patch.plane_valid = true;
    constexpr double kMaxGrad = 1.7320508075688772; // tan(60°)
    const double grad_mag_squared =
        patch.gradient_x * patch.gradient_x + patch.gradient_y * patch.gradient_y;
    if ( grad_mag_squared > kMaxGrad * kMaxGrad ) {
      const double scale = kMaxGrad / std::sqrt( grad_mag_squared );
      patch.gradient_x *= scale;
      patch.gradient_y *= scale;
      patch.plane_valid = false;
    }
    patch.origin.z() = plane.center_plane_z;
  } else {
    patch.plane_valid = false;
    patch.gradient_x = 0.0f;
    patch.gradient_y = 0.0f;
    // If no plane fit, set patch z to min of height range
    patch.origin.z() = patch.min;
  }
}

bool pointBelongsInPatch( const WavefrontPatch &patch, Eigen::Index row, Eigen::Index col,
                          const hector_math::Vector3f &point,
                          const WavefrontIntegratorSettings &settings, double resolution )
{
  const double z_plane = map_bag::getPlaneZAt( patch.origin, patch.gradient_x, patch.gradient_y,
                                               point.head<2>().cast<double>() );
  if ( !std::isfinite( z_plane ) )
    return false;

  // Outer gate: reject if the point is beyond patch_max_height from the plane.
  if ( std::abs( point.z() - z_plane ) > settings.patch_max_height )
    return false;

  const float &raw_cell_value = patch.cells( row, col ).ground.value;
  const double cell_value = map_bag::IsUnknownValue( raw_cell_value ) ? z_plane : raw_cell_value;
  // For min the patch max height is used instead, the patches should be checked in z-order lowest
  // to highest, so higher patches will not steal points from lower patches.
  const double min_val = std::min<double>( cell_value, z_plane ) - settings.patch_max_height;
  const double max_val = std::max<double>( cell_value, z_plane ) + settings.split_threshold;
  return min_val < point.z() && point.z() < max_val;
}

} // namespace map_bag::integrators::wavefront
