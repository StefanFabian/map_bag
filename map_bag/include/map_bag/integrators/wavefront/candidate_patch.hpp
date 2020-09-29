//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_CANDIDATE_PATCH_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_CANDIDATE_PATCH_HPP

#include "map_bag/integrators/sensor.hpp"
#include "map_bag/integrators/wavefront/wavefront_integrator_settings.hpp"
#include "map_bag/integrators/wavefront/wavefront_patch.hpp"
#include <cmath>

namespace map_bag::integrators::wavefront
{

struct CandidatePatch : public WavefrontPatch {
  using SharedPtr = std::shared_ptr<CandidatePatch>;
  using ConstSharedPtr = std::shared_ptr<const CandidatePatch>;

  //! Per-cell lower bound of observed elevation. Needed for connectivity checks.
  //! Map patches collapse to a single resolved surface and therefore do not carry this grid.
  hector_math::GridMapf min_data;
  map_bag::clock::time_point creation_time;
  float score = 0.0f;
  // For debugging
  float last_ell = 0.0f;
  float seed_z = 0.0f;
  int region_index = 0;
  bool consumed = false;
  bool expansion_candidate = false;
};

CandidatePatch createCandidatePatch( const MapIndex &index, float z, double resolution,
                                     const WavefrontIntegratorSettings &settings,
                                     const map_bag::clock::time_point &now );

void updateCeilingProbability( const Sensor &sensor, const map_bag::clock::time_point &stamp,
                               CandidatePatch &patch, double resolution );

} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_CANDIDATE_PATCH_HPP
