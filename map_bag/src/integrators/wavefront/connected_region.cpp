//
// Created by stefan.
//

#include "map_bag/integrators/wavefront/connected_region.hpp"
#include "map_bag/integrators/wavefront/candidate_manager.hpp"
#include <unordered_map>
#include <unordered_set>

namespace map_bag::integrators::wavefront
{
namespace
{
//! Entry side of the patch a region is started at: it is not entered from anywhere.
constexpr int kNoSide = -1;

//! The sides that can be reached inside the patch after entering it through entry_side. Never
//! contains entry_side itself, leaving through it would only lead back where the traversal came
//! from.
SideMask traversableSides( const WavefrontPatch &patch, int entry_side )
{
  SideMask mask = 0;
  for ( int side = 0; side < 4; ++side ) {
    const bool traversable = entry_side == kNoSide
                                 ? patch.traversability.hasConnections( side )
                                 : patch.traversability.isTraversable( entry_side, side );
    if ( traversable )
      mask |= sideBit( side );
  }
  return mask;
}
} // namespace

std::vector<ConnectedRegion> findConnectedRegions( CandidateManager &candidates, int min_size )
{
  //! A patch reached by the traversal and the side it was entered through. The same patch can be
  //! entered through multiple sides, each opening up a different set of sides to continue through.
  struct State {
    CandidatePatch *patch;
    int entry_side;
  };

  std::vector<ConnectedRegion> regions;
  // Patches of a region are never picked up by another region, even if the region was dropped for
  // being too small. Otherwise the same patches would be traversed again for every seed.
  std::unordered_set<const CandidatePatch *> assigned;
  std::unordered_map<const CandidatePatch *, SideMask> entered_sides;
  std::unordered_map<const CandidatePatch *, size_t> region_index;
  std::vector<State> queue;

  for ( auto &seed : candidates ) {
    if ( assigned.count( &seed ) || !seed.canCreateNewMap() )
      continue;

    ConnectedRegion region;
    entered_sides.clear();
    region_index.clear();
    queue.assign( 1, State{ &seed, kNoSide } );

    for ( size_t head = 0; head < queue.size(); ++head ) {
      const State state = queue[head];
      CandidatePatch &current = *state.patch;
      const SideMask exits = traversableSides( current, state.entry_side );

      const auto [it, inserted] = region_index.emplace( &current, region.patches.size() );
      if ( inserted )
        region.patches.push_back( RegionPatch{ &current, 0 } );
      RegionPatch &region_patch = region.patches[it->second];
      // The border the patch was entered through is part of the region's traversal, too.
      region_patch.reachable_sides |= exits;
      if ( state.entry_side != kNoSide )
        region_patch.reachable_sides |= sideBit( state.entry_side );

      for ( int side = 0; side < 4; ++side ) {
        if ( !( exits & sideBit( side ) ) )
          continue;
        const MapIndex index = neighbourIndex( current.index, side );
        const int entry_side = oppositeSide( side );
        const auto &bucket = candidates.getBucket( index );
        if ( !bucket )
          continue;
        for ( auto &other : bucket.value().get() ) {
          if ( other.ceiling_log_odds > 0 )
            continue;
          if ( assigned.count( &other ) || !current.isConnectedTo( other, candidates.settings() ) )
            continue;
          SideMask &entered = entered_sides[&other];
          if ( entered & sideBit( entry_side ) )
            continue;
          entered |= sideBit( entry_side );
          queue.push_back( State{ &other, entry_side } );
        }
      }
    }

    for ( const auto &region_patch : region.patches ) assigned.insert( region_patch.patch );
    if ( static_cast<int>( region.patches.size() ) >= min_size )
      regions.push_back( std::move( region ) );
  }

  return regions;
}
} // namespace map_bag::integrators::wavefront
