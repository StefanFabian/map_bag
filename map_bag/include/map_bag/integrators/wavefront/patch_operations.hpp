//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_PATCH_OPERATIONS_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_PATCH_OPERATIONS_HPP

#include "map_bag/integrators/sensor.hpp"
#include "map_bag/integrators/wavefront/candidate_patch.hpp"
#include "map_bag/integrators/wavefront/map_patch.hpp"
#include "map_bag/integrators/wavefront/wavefront_integrator_settings.hpp"
#include <set>
#include <unordered_map>
#include <vector>

namespace map_bag::integrators::wavefront
{

using PatchKey = uint32_t;

inline PatchKey getPatchKey( Eigen::Index row, Eigen::Index col )
{
  return ( static_cast<uint32_t>( row ) << 16 ) | ( static_cast<uint32_t>( col ) & 0xFFFF );
}

//! Bayesian elevation update with an innovation gate. Returns true when the cell value/variance
//! were modified.
bool updateElevationMeasurement( Measurement &value, const Measurement &measurement,
                                 const WavefrontIntegratorSettings &settings );

struct MergeResult {
  int cells_merged = 0;
  int cells_known = 0;

  bool fullyMerged( int min_cells ) const { return cells_known - cells_merged < min_cells; }
};

//! Absorbs per-cell elevations from a candidate (source) into a map patch (target). Same source
//! mutation as the candidate-to-candidate overload; target carries no per-cell min grid.
bool mergePatch( WavefrontPatch &target, CandidatePatch &source, double resolution,
                 const WavefrontIntegratorSettings &settings );

void updatePatchStatistics( const map_bag::clock::time_point &stamp, WavefrontPatch &patch,
                            const WavefrontIntegratorSettings &settings, double resolution );

void updatePatchPlane( WavefrontPatch &patch, double resolution );

//! Returns true if the point should be considered part of the patch.
//! Row and col are the patch cell coordinates of the point.
bool pointBelongsInPatch( const WavefrontPatch &patch, Eigen::Index row, Eigen::Index col,
                          const hector_math::Vector3f &point,
                          const WavefrontIntegratorSettings &settings, double resolution );

int countCandidateNeighboursFromSet( const CandidatePatch &candidate,
                                     const std::set<MapIndex> &occupied );

int countCandidateNeighboursFromIndex(
    const CandidatePatch &candidate,
    const std::unordered_map<MapIndex, std::vector<CandidatePatch::SharedPtr>> &index );

} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_PATCH_OPERATIONS_HPP
