//
// Created by stefan on 01.08.24.
//

#include "map_bag/_internal/defs.hpp"
#include <cmath>
#include <random>
#include <sstream>
#include <string>

namespace map_bag
{
#ifndef MAP_BAG_UNKNOWN_VALUE
#if __FINITE_MATH_ONLY__
// Fast math sets finite math only, so we can't use NaN as unknown value.
#define MAP_BAG_UNKNOWN_VALUE -1337133713371337.0f
#else
#define MAP_BAG_UNKNOWN_VALUE std::numeric_limits<float>::quiet_NaN()
#endif
#endif
const float UnknownValue = ( MAP_BAG_UNKNOWN_VALUE );

bool IsUnknownValue( const float value ) noexcept
{
  return std::isnan( UnknownValue ) ? std::isnan( value ) : value == UnknownValue;
}

bool IsKnownValue( const float value ) noexcept { return !IsUnknownValue( value ); }

bool IsMapIdEmpty( const map_id_t &id ) noexcept { return id.empty(); }

map_id_t GenerateMapId() noexcept
{
  static const std::string characters = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
  std::random_device rd;
  std::mt19937 engine{ rd() };
  std::uniform_int_distribution dist{ 0, static_cast<int>( characters.size() ) - 1 };

  std::stringstream ss;
  for ( size_t i = 0; i < 8; ++i ) { ss << characters[dist( engine )]; }
  return ss.str();
}
} // namespace map_bag
