//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_CONNECTED_REGION_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_CONNECTED_REGION_HPP

#include "map_bag/integrators/wavefront/candidate_patch.hpp"
#include <vector>

namespace map_bag::integrators::wavefront
{
class CandidateManager;

//! A candidate patch of a connected region together with the sides of the patch the region's
//! traversal reaches. Anything outside the region, e.g. a patch of a neighbouring map, is only
//! reachable through one of these sides.
struct RegionPatch {
  CandidatePatch *patch = nullptr;
  SideMask reachable_sides = 0;

  bool reaches( int side ) const { return ( reachable_sides & sideBit( side ) ) != 0; }
};

//! Candidate patches forming a single traversable area: every patch can be reached from the patch
//! the region was started at by crossing shared, traversable patch borders.
struct ConnectedRegion {
  std::vector<RegionPatch> patches;
};

//! Groups the candidates into regions that are connected in the traversability graph. A region is
//! grown from a candidate that can create a new map; a neighbour joins it if the shared border is
//! traversable (see WavefrontPatch::isConnectedTo) and the patch it is entered from can be
//! traversed from the side it was entered through to the side facing the neighbour.
//! Regions with fewer than min_size patches are dropped. Every candidate ends up in at most one
//! region, even if its region was dropped.
std::vector<ConnectedRegion> findConnectedRegions( CandidateManager &candidates, int min_size );

} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_CONNECTED_REGION_HPP
