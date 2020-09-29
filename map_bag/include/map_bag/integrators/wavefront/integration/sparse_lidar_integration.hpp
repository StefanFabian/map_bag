//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_LIDAR_INTEGRATION_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_LIDAR_INTEGRATION_HPP

#include "map_bag/integrators/sensor.hpp"
#include "map_bag/integrators/wavefront/candidate_patch.hpp"
#include "map_bag/integrators/wavefront/map_patch.hpp"
#include "map_bag/integrators/wavefront/patch_operations.hpp"
#include "map_bag/integrators/wavefront/wavefront_integrator_settings.hpp"

namespace map_bag::integrators::wavefront::sparse_lidar_integration
{

//! Records a point sample into the patch's per-cell scan buffer (scan_value/scan_variance), keeping
//! only the highest measurement per cell. The buffered scan is folded into the resolved
//! value/variance later by integrateScanInMapPatch, so each cell receives exactly one update per
//! scan. Assumes the caller has already gated the point with pointBelongsInPatch (split_threshold).
//! Returns false only when the point falls outside the patch's data grid.
bool collectInMapPatch( MapPatch &patch, const hector_math::Vector3f &point, const Sensor &sensor,
                        double resolution );

//! Folds the buffered per-cell scan (collectInMapPatch) into the resolved elevation, running the
//! Bayesian update / freespace clearing exactly once per cell, then clears the scan buffer back to
//! unknown. Increments patch.update_count and updates patch.min/max for cells that changed.
void integrateScanInMapPatch( MapPatch &patch, const Sensor &sensor, double resolution,
                              const WavefrontIntegratorSettings &settings );

//! Records a point sample into the candidate's per-cell scan buffer (scan_value/scan_variance),
//! keeping only the highest measurement per cell. The buffered scan is folded into the resolved
//! value/variance later by integrateScanInCandidatePatch, so each cell receives exactly one update
//! per scan.
//! @p row and @p col are the cell indices of the point in the patch's elevation grid.
//! @returns True if the point was accepted, false if it falls outside the patch's per-cell
//! elevation range (with freespace_merge_threshold gate width).
bool collectInCandidatePatch( CandidatePatch &patch, Eigen::Index row, Eigen::Index col,
                              const hector_math::Vector3f &point, const Sensor &sensor,
                              double resolution, const WavefrontIntegratorSettings &settings );

//! Folds the buffered per-cell scan (collectInCandidatePatch) into the resolved value/variance and
//! per-cell min, once per cell, then clears the scan buffer back to unknown. Increments
//! patch.update_count and updates patch.min/max for cells that changed.
void integrateScanInCandidatePatch( CandidatePatch &patch, const Sensor &sensor, double resolution,
                                    const WavefrontIntegratorSettings &settings );

} // namespace map_bag::integrators::wavefront::sparse_lidar_integration

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_LIDAR_INTEGRATION_HPP
