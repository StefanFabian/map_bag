//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_SETTINGS_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_SETTINGS_HPP

#include "map_bag/integrators/integrator_settings.hpp"
#include <Eigen/Core>

namespace map_bag::integrators::wavefront
{

struct WavefrontIntegratorSettings : public IntegratorSettings {
  //! Size of a patch in meters. Should typically be set to a value slightly above the robot's footprint diameter.
  float patch_size_m = 1.0f;
  //! Edge length of a coarse cell in map cells. Coarse cells aggregate the per-cell min/max used
  //! for the connectivity checks and the known percentage.
  //! Must be a power of two so map layers can mirror the coarse grid.
  int coarse_resolution_factor = 4;
  float split_threshold = 0.5f;
  float traversable_height_threshold = 0.4f;
  //! Maximum height difference between min and max of a patch.
  //! Set this to a value significantly above the robot's maximum step traversal height.
  float patch_max_height = 1.5f;
  //! Maximum number of candidate patches to keep in memory.
  //! Higher numbers lose less information but increase memory usage and computation time.
  size_t max_candidates = 200;
  int map_creation_min_ground_patches = 2;
  //! Patches of this distance (measured in patches) around the sensor's current position can be
  //! immediately considered for new maps.
  int map_creation_sensor_adjacency_patches = 1;
  //! How long currently considered ceiling candidates are protected from
  //! sensor height-based eviction to allow for counter evidence to be collected.
  int candidate_ceiling_eviction_grace_seconds = 3;
  //! Time after which unhit maps are removed from integrator cache to save memory
  //! and computation time.
  int map_idle_timeout = 30;

  //! Number of standard deviations used in the Kalman gate to determine
  //! whether a measurement should be integrated in current measurement or
  //! treated as new independent measurement (e.g. higher surface).
  float kalman_gate_std_devs = 2.0f;
  //! Threshold for merging points or height ranges.
  //! Should typically be set to the minimum height of the robot's body
  //! as it limits the minimal underpass height.
  float freespace_merge_threshold = 0.5f;
  int min_cells_for_merge = 5;
  //! Fraction of total patch cells. If fewer known cells remain in the source
  //! candidate after a merge, the source is discarded.
  float patch_merge_discard_if_below_known_ratio = 0.1f;

  double clearance_min_obstacle_size_squared = 0.02f * 0.02f;
  // The minimum number of expected hits for a cell to allow clearing it.
  // This is derived from the probability of receiving at least one hit at the cell value
  // for an obstacle of the minimum size.
  float clearance_min_expected_hits = -std::log( 1 - 0.99 );

  // Eviction scoring parameters that control which candidates are evicted when the max_candidates limit is reached.
  float eviction_distance_decay_rate = 0.3f;
  float eviction_time_decay_rate = 0.05f;
  float eviction_floor_preference_multiplier = 0.05f;
  float eviction_known_percentage_multiplier = 0.5f;

  Eigen::Index cellsPerPatch( float resolution ) const
  {
    Eigen::Index cells = std::ceil( patch_size_m / resolution - 1E-6 );
    cells = ( ( cells + coarse_resolution_factor - 1 ) / coarse_resolution_factor ) *
            coarse_resolution_factor;
    return cells;
  }
};

} // namespace map_bag::integrators::wavefront

#endif
