//
// Created by stefan on 26.06.24.
//

#ifndef MAP_BAG_DEFS_H
#define MAP_BAG_DEFS_H

#include <chrono>
#include <hector_math/types/eigen.h>
#include <memory>

#define MAP_BAG_PTR_DEFINITIONS( ClassName )                                                       \
  using SharedPtr = std::shared_ptr<ClassName>;                                                    \
  using ConstSharedPtr = std::shared_ptr<const ClassName>

namespace map_bag
{
using clock = std::chrono::system_clock;

//! The value for unknown fields. Due not use this for comparisons, use IsUnknownValue(float) instead.
extern const float UnknownValue;

// Create a grid map of the given size filled with UnknownValue.
inline hector_math::GridMapf createEmptyMap( Eigen::Index rows, Eigen::Index cols )
{
  return hector_math::GridMapf::Constant( rows, cols, UnknownValue );
}

//! Returns true if the value is unknown and therefore not valid.
bool IsUnknownValue( float value ) noexcept;

//! Inverse of IsUnknownValue. Returns true if the value is valid / known.
bool IsKnownValue( float value ) noexcept;

using map_id_t = std::string;

bool IsMapIdEmpty( const map_id_t &id ) noexcept;

map_id_t GenerateMapId() noexcept;
} // namespace map_bag

#endif // MAP_BAG_DEFS_H
