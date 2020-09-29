//
// Created by Stefan Fabian on 29.03.21.
//

#ifndef MAP_BAG_IO_HPP
#define MAP_BAG_IO_HPP

#include "map_bag/map_bag.hpp"
#include <istream>
#include <ostream>

namespace map_bag
{
namespace io
{

/*!
 * Format of a MapBag binary file (.mapbag) version 3:
 * -  3 BYTES Binary encoded "WHM"
 * -  1 BYTE RESERVED
 * -  2 BYTE VERSION
 * -  2 BYTE MINIMUM VERSION
 * - 24 BYTES RESERVED
 * -  4 BYTES Resolution (float)
 * -  4 BYTES Merge distance (float) - OUTDATED
 * -  4 BYTES Max submap size (int) - OUTDATED
 * -  4 BYTES Min Map Growth (int) - OUTDATED
 * -  4 BYTES Min Map Overlap (int) - OUTDATED
 * -  4 BYTES Branch Z Difference (float) - OUTDATED
 * - 38 BYTES RESERVED
 * -  2 BYTES Length of elevation frame string (unsigned short)
 * -    ASCII encoded elevation frame string
 * -  X Map Frames
 *
 * Map Frame:
 * -  4 BYTES Binary encoded "HMAP"
 * -  4 BYTES Position X as float
 * -  4 BYTES Position Y as float
 * -  4 BYTES Position Z as float
 * -  4 BYTES ONE (float)
 * - 12 BYTES ZERO (float)
 * -  4 BYTES Plane Alpha
 * -  4 BYTES Plane Beta
 * - 24 BYTES RESERVED
 * -  4 BYTES Row count as unsigned int32
 * -  4 BYTES Column count as unsigned int32
 * -  Row count * Column count * 4 BYTES elevation content as float stored in column major
 *
 *
 * @param output The stream to write to
 * @return The MapBag stored in the given file or nullptr if failed to load
 */
void writeToStream( const MapBag &bag, std::ostream &output );

//! @copydoc writeToStream(const MapBag &, std::ostream &)
MapBag::SharedPtr loadFromStream( std::istream &input );
} // namespace io
} // namespace map_bag

#endif // MAP_BAG_IO_HPP
