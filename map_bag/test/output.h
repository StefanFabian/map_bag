#pragma once

#include <map_bag/math/index.hpp>
#include <ostream>

namespace hector_math
{
std::ostream &operator<<( std::ostream &stream, const hector_math::BlockIndices &block )
{
  return stream << "x0: " << block.x0 << ", y0: " << block.y0 << ", rows: " << block.rows
                << ", cols: " << block.cols;
}
} // namespace hector_math

namespace map_bag
{

std::ostream &operator<<( std::ostream &os, const map_bag::MapIndex &index )
{
  os << "MapIndex{row=" << index.row << ", col=" << index.col << "}";
  return os;
}

std::ostream &operator<<( std::ostream &os, const map_bag::MapBagIndex &index )
{
  os << "MapBagIndex{map_id=" << index.map_id << ", index=" << index.index << "}";
  return os;
}

std::ostream &operator<<( std::ostream &os, const map_bag::MapRealIndex &index )
{
  int precision = os.precision();
  std::ios::fmtflags flags = os.flags();
  os.precision( 3 );
  os.flags( flags | std::ios::fixed );
  os << "MapIndex{row=" << index.row << ", col=" << index.col << "}";
  os.precision( precision );
  os.flags( flags );
  return os;
}

std::ostream &operator<<( std::ostream &os, const map_bag::MapBagRealIndex &index )
{
  os << "MapBagIndex{map_id=" << index.map_id << ", index=" << index.index << "}";
  return os;
}

std::ostream &operator<<( std::ostream &os, const map_bag::Map3DIndex &index )
{
  os << "Map3DIndex{row=" << index.row << ", col=" << index.col << ", layer=" << index.layer << "}";
  return os;
}

std::ostream &operator<<( std::ostream &os, const map_bag::MapBag3DIndex &index )
{
  os << "MapBag3DIndex{map_id=" << index.map_id << ", index=" << index.index << "}";
  return os;
}

} // namespace map_bag
