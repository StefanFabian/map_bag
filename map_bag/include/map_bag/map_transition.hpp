//
// Created by Stefan Fabian on 24.02.26.
//

#ifndef MAP_BAG_MAP_TRANSITION_HPP
#define MAP_BAG_MAP_TRANSITION_HPP

#include "map_bag/_internal/defs.hpp"
#include <hector_math/types/eigen.h>
#include <vector>

namespace map_bag
{

/*!
 * @brief Describes a transition between two maps in a MapBag.
 *
 * A transition encodes that a rectangular subblock in the source map overlaps with
 * (or corresponds to) a rectangular subblock in a target map, allowing an agent to
 * switch from the source map to the target map.
 *
 * Multiple transitions to the same target map are permitted (e.g., a hallway that
 * connects to the same room at two different doors).
 *
 * Block indices are in the base resolution coordinate space of each respective map.
 */
struct MapTransition {
  //! The ID of the target map that this transition leads to.
  map_id_t target_map_id;

  //! The subblock in THIS (source) map that is shared / overlapping.
  hector_math::BlockIndices source_block;

  //! The corresponding subblock in the TARGET map.
  hector_math::BlockIndices target_block;

  bool operator==( const MapTransition &other ) const
  {
    return target_map_id == other.target_map_id && source_block == other.source_block &&
           target_block == other.target_block;
  }

  bool operator!=( const MapTransition &other ) const { return !( *this == other ); }
};

} // namespace map_bag

#endif // MAP_BAG_MAP_TRANSITION_HPP
