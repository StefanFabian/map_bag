//
// Created by stefan.
//

#include "map_bag/integrators/wavefront/candidate_patch.hpp"
#include "map_bag/integrators/wavefront/patch_operations.hpp"
#include "map_bag/math/operations.hpp"

namespace map_bag::integrators::wavefront
{

CandidatePatch createCandidatePatch( const MapIndex &index, float z, double resolution,
                                     const WavefrontIntegratorSettings &settings,
                                     const map_bag::clock::time_point &now )
{
  const Eigen::Index patch_size_cells = settings.cellsPerPatch( resolution );
  const Eigen::Index coarse_cells = patch_size_cells / settings.coarse_resolution_factor;
  CandidatePatch patch;
  patch.index = index;
  patch.origin.head<2>() =
      computePatchOrigin( index.row, index.col, patch_size_cells, resolution ).cast<double>();
  patch.origin.z() = z;
  patch.cells = Grid2D<Patch::Cell>( patch_size_cells, patch_size_cells );
  patch.min_data = createEmptyMap( patch_size_cells, patch_size_cells );
  patch.coarse_cells = Grid2D<CandidatePatch::CoarseCell>( coarse_cells, coarse_cells );
  patch.creation_time = now;
  patch.last_update = now;
  patch.min = z;
  patch.max = z;
  patch.seed_z = z;
  return patch;
}

void updateCeilingProbability( const Sensor &sensor, const map_bag::clock::time_point &stamp,
                               CandidatePatch &patch, double resolution )
{
  constexpr float log_odds_lock = 10.0f;
  // --- Ceiling classification (log-odds Bayesian filter) ---
  if ( std::abs( patch.ceiling_log_odds ) >= log_odds_lock ) {
    return;
  }
  constexpr float L = 6.0f; // range-scale parameter
  constexpr float sigma = 3.5f;
  constexpr float w_dist = 0.5f;   // Weight of plane distance term
  constexpr float w_elev = 0.5f;   // Weight of elevation angle term
  constexpr float MIN_ELL = 0.01f; // Minimum observation update to count

  const hector_math::Vector3d sensor_pos = sensor.pose.translation();
  const double gamma = std::atan2( patch.origin.z() - sensor_pos.z(),
                                   ( patch.origin.head<2>() - sensor_pos.head<2>() ).norm() );

  const hector_math::Vector3d to_sensor = sensor_pos - patch.origin;
  const double d_patch_squared = to_sensor.squaredNorm();
  const double d_plane =
      patch.plane_valid ? patch.planeDistanceTo( sensor_pos ) : sensor_pos.z() - patch.min;

  const double ell_dist = -std::tanh( std::copysign( d_plane * d_plane, d_plane ) / sigma );
  const double ell_elev = std::copysign( ( 4 / ( M_PI * M_PI ) ) * gamma * gamma,
                                         gamma ); // std::tanh( (3 * 2 / M_PI) * gamma );
  const double w_range = 1 / ( 1 + d_patch_squared / ( L * L ) );
  // Weight slope by flatness, reducing the distance impact of high-slope planes.
  // Using a Hill function (n=1 would be cos^2(theta)) with n=2 to get a steeper drop around 60°
  const double tan_theta_squared =
      patch.gradient_x * patch.gradient_x + patch.gradient_y * patch.gradient_y;
  const double max_slope_scale = std::tan( 60 * M_PI / 180 );
  const double r = tan_theta_squared / ( max_slope_scale * max_slope_scale );
  const double w_slope = 1 / ( 1 + r * r );
  const double w_known =
      1 - std::exp( -( patch.percentage_known * patch.percentage_known ) / ( 0.4 * 0.4 ) );
  const double ell = w_known * w_range * ( w_slope * w_dist * ell_dist + w_elev * ell_elev );
  patch.last_ell = ell;
  if ( std::abs( ell ) < MIN_ELL )
    return;
  patch.ceiling_log_odds += ell;
  patch.ceiling_log_odds = std::clamp( patch.ceiling_log_odds, -log_odds_lock, log_odds_lock );
}

} // namespace map_bag::integrators::wavefront
