//
// Created by stefan on 11.10.24.
//

#ifndef MAP_BAG_STATISTICS_HPP
#define MAP_BAG_STATISTICS_HPP

#include "map_bag/map.hpp"

namespace map_bag
{

/*!
 * @brief Computes the percentage of known values in a map.
 * @return A number between 0 if all values in the map are unknown and 1 if all values are known.
 */
double percentageKnown( const hector_math::GridMapf &map );

//! @copydoc percentageKnown( const hector_math::GridMapf &map )
double percentageKnown( const Map &map );

/*!
 * @brief Computes the mean of the known values in the map.
 * If none of the values in the map are known, the function returns UnknownValue.
 * @return The mean value of all known values in the map.
 */
double stableMean( const hector_math::GridMapf &map );

} // namespace map_bag

#endif // MAP_BAG_STATISTICS_HPP
