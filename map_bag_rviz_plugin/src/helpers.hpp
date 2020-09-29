//
// Created by stefan on 05.06.24.
//

#ifndef MAP_BAG_RVIZ_PLUGIN_HELPERS_HPP
#define MAP_BAG_RVIZ_PLUGIN_HELPERS_HPP

#include <bit>

namespace map_bag_rviz_plugin
{

inline size_t bit_ceil( size_t value )
{
#if __cplusplus >= 202002L
  return std::bit_ceil( value );
#else
  if ( value == 0 )
    return 1;
  --value;
  value |= value >> 1;
  value |= value >> 2;
  value |= value >> 4;
  value |= value >> 8;
  value |= value >> 16;
  value |= value >> 32;
  return value + 1;
#endif
}
} // namespace map_bag_rviz_plugin

#endif // MAP_BAG_RVIZ_PLUGIN_HELPERS_HPP
