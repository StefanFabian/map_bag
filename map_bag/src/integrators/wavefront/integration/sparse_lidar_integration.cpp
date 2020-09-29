//
// Created by stefan.
//

#include "map_bag/integrators/wavefront/integration/sparse_lidar_integration.hpp"
#include <hector_math/iterators/eigen_iterator.h>
#include <hector_math/map_operations/fit_plane.h>
#include <map_bag/math/operations.hpp>

namespace map_bag::integrators::wavefront::sparse_lidar_integration
{

bool collectInMapPatch( MapPatch &patch, const hector_math::Vector3f &point, const Sensor &sensor,
                        double resolution )
{
  Eigen::Index row, col;
  if ( !map_bag::math::coordinateToIndex( patch.origin.head<2>(), patch.cells.rows(),
                                          patch.cells.cols(), point.head<2>().cast<double>(), row,
                                          col, resolution ) ) {
    return false;
  }
  Patch::Cell &cell = patch.cells( row, col );
  // Keep only the highest scan point per cell. Folding a single measurement per cell keeps the
  // freespace clearing from over-counting when many points land in one cell during a scan.
  if ( map_bag::IsKnownValue( cell.scan.value ) && point.z() <= cell.scan.value )
    return true;
  cell.scan.value = point.z();
  cell.scan.variance =
      sensor.computeVerticalVariance( point.head<3>(), static_cast<float>( resolution ) );
  patch.updated_in_current_scan = true;
  return true;
}

namespace
{
void integrateScanValueInCell( MapPatch &patch, Eigen::Index row, Eigen::Index col,
                               const Sensor &sensor, double resolution,
                               const WavefrontIntegratorSettings &settings )
{
  const Eigen::Index N = patch.cells.rows();
  const double half = ( N - 1 ) / 2.0;
  Patch::Cell &cell = patch.cells( row, col );
  if ( map_bag::IsUnknownValue( cell.scan.value ) )
    return;
  const Measurement scan = cell.scan;
  cell.scan = {}; // Reset scan value to unknown after processing it

  const float z_plane_offset = static_cast<float>( ( row - half ) * resolution * patch.gradient_x +
                                                   ( col - half ) * resolution * patch.gradient_y );
  const float upper_limit = patch.min + settings.patch_max_height + z_plane_offset;
  const float lower_limit = patch.max - settings.patch_max_height + z_plane_offset;
  MapPatch::ClearingCell &clearing_cell = patch.clearing_cells( row, col );

  patch.min = std::min( patch.min, std::max( scan.value, lower_limit ) - z_plane_offset );
  patch.max = std::max( patch.max, scan.value );
  if ( map_bag::IsUnknownValue( cell.ground.value ) ) {
    cell.ground = scan;
    clearing_cell = {};
    patch.update_count++;
    return;
  }

  const float clear_height =
      std::min( cell.ground.value, scan.value + settings.freespace_merge_threshold );
  const hector_math::Vector2d cell_xy =
      patch.origin.head<2>() +
      hector_math::Vector2d( ( row - half ) * resolution, ( col - half ) * resolution );
  // Only update cells if the sensor can see sufficient information to update or clear the cell
  if ( !sensor.isInFieldOfView( Eigen::Vector3d( cell_xy.x(), cell_xy.y(), clear_height ) ) )
    return;

  if ( updateElevationMeasurement( cell.ground, scan, settings ) ) {
    // TODO: This can't handle holes in walls appearing (value > new_value + freespace_threshold).
    // A consistent measurement discards the competing hypothesis and its evidence.
    clearing_cell = {};
    patch.update_count++;
  } else {
    // Measurement contradicts the current cell value and can not be merged. It feeds the competing
    // hypothesis, which starts from the first contradicting measurement: seeding it from the cell
    // value would give later measurements a negligible Kalman gain against the cell's variance.
    if ( !map_bag::IsKnownValue( clearing_cell.replacement.value ) ) {
      clearing_cell.replacement = scan;
    } else {
      // Update clearing cell with ungated Kalman filter
      const float diff = scan.value - clearing_cell.replacement.value;
      const float K = clearing_cell.replacement.variance /
                      ( clearing_cell.replacement.variance + scan.variance );
      clearing_cell.replacement.value += K * diff;
      clearing_cell.replacement.variance = ( 1.0f - K ) * clearing_cell.replacement.variance;
    }
    const float r_squared = ( cell_xy - sensor.pose.translation().head<2>() ).squaredNorm();
    const double target_solid_angle = settings.clearance_min_obstacle_size_squared / r_squared;
    const float mu = ( sensor.points_per_scan * target_solid_angle ) / sensor.fov_solid_angle;
    clearing_cell.expected_number_of_hits += mu;
    if ( clearing_cell.expected_number_of_hits > settings.clearance_min_expected_hits ) {
      // Clear cell if the expected number of hits at the clearing cell value is above the threshold.
      cell.ground = clearing_cell.replacement;
      clearing_cell = {};
      patch.update_count++;
    }
  }
}
} // namespace

void integrateScanInMapPatch( MapPatch &patch, const Sensor &sensor, double resolution,
                              const WavefrontIntegratorSettings &settings )
{
  const Eigen::Index N = patch.cells.rows();
  for ( Eigen::Index col = 0; col < patch.cells.cols(); ++col ) {
    for ( Eigen::Index row = 0; row < N; ++row ) {
      integrateScanValueInCell( patch, row, col, sensor, resolution, settings );
    }
  }
  patch.updated_in_current_scan = false;
}

bool collectInCandidatePatch( CandidatePatch &patch, Eigen::Index row, Eigen::Index col,
                              const hector_math::Vector3f &point, const Sensor &sensor,
                              double resolution, const WavefrontIntegratorSettings &settings )
{
  if ( patch.min > point.z() || patch.min + settings.freespace_merge_threshold < point.z() ) {
    const Eigen::Index N = patch.cells.rows();
    const float z_plane_offset = ( row - ( N - 1 ) / 2.0f ) * resolution * patch.gradient_x +
                                 ( col - ( N - 1 ) / 2.0f ) * resolution * patch.gradient_y;
    const float upper_limit = patch.min + settings.patch_max_height + z_plane_offset;
    const float lower_limit = patch.max - settings.patch_max_height + z_plane_offset;
    if ( point.z() < lower_limit || point.z() > upper_limit )
      return false;
  }

  Patch::Cell &cell = patch.cells( row, col );
  auto &min_value = patch.min_data( row, col );
  // Gate against the resolved value/min from prior scans: only merge into the patch if no gap larger
  // than the freespace merge threshold. A rejected point signals the caller to create a new patch.
  if ( map_bag::IsKnownValue( cell.ground.value ) ) {
    const float gate = settings.freespace_merge_threshold;
    const float current_top =
        map_bag::IsKnownValue( cell.scan.value ) ? cell.scan.value : cell.ground.value;
    if ( point.z() > current_top + gate || point.z() < min_value - gate ) {
      return false;
    }
  }
  min_value = map_bag::IsKnownValue( min_value ) ? std::min( min_value, point.z() ) : point.z();
  patch.min = std::min( patch.min, point.z() );
  patch.max = std::max( patch.max, point.z() );

  // Keep only the highest scan point per cell.
  if ( map_bag::IsKnownValue( cell.scan.value ) && point.z() <= cell.scan.value ) {
    return true;
  }
  cell.scan.value = point.z();
  cell.scan.variance =
      sensor.computeVerticalVariance( point.head<3>(), static_cast<float>( resolution ) );
  patch.updated_in_current_scan = true;
  return true;
}

void integrateScanInCandidatePatch( CandidatePatch &patch, const Sensor &sensor, double resolution,
                                    const WavefrontIntegratorSettings &settings )
{
  const Eigen::Index N = patch.cells.rows();
  for ( Eigen::Index col = 0; col < N; ++col ) {
    for ( Eigen::Index row = 0; row < N; ++row ) {
      Patch::Cell &cell = patch.cells( row, col );
      if ( map_bag::IsUnknownValue( cell.scan.value ) )
        continue;
      const Measurement scan = cell.scan;
      cell.scan = {}; // Reset scan value to unknown after processing it

      if ( map_bag::IsUnknownValue( cell.ground.value ) ) {
        cell.ground = scan;
        patch.update_count++;
      } else if ( updateElevationMeasurement( cell.ground, scan, settings ) ) {
        patch.update_count++;
      }
    }
  }
  patch.updated_in_current_scan = false;
}

} // namespace map_bag::integrators::wavefront::sparse_lidar_integration
