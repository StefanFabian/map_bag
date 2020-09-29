//
// Created by stefan on 13.02.23.
//

#ifndef MAP_BAG_INTERPOLATION_HPP
#define MAP_BAG_INTERPOLATION_HPP

#include "map_bag/math/index.hpp"
#include <hector_math/types.h>

namespace map_bag
{
enum class InterpolationMethod { Bilinear };

namespace interpolation
{

/*!
 * Applies the given function to the values in the input elevation and performs bilinear interpolation on
 * the returned values. The returned type has to support multiplication by scalars and addition.
 * @param map The discrete input elevation on which to perform the interpolation.
 * @param index The scalar index in the input elevation.
 * @param fn The optional function to apply to the values in elevation before interpolating.
 * @return The interpolated value at the given real index.
 */
template<typename Scalar, typename DataType, typename Fn>
#if ( ( defined( _MSVC_LANG ) && _MSVC_LANG >= 201402L ) || __cplusplus >= 201402L )
auto bilinear( const hector_math::GridMap<DataType> &map, const MapRealIndex &index, const Fn &&fn );
#else
Scalar bilinear( const hector_math::GridMap<DataType> &elevation, const MapRealIndex &index,
                 const Fn &&fn );
#endif

/*!
 * Performs bilinear interpolation for the given index directly on the values in the given elevation.
 * @return The interpolated value at the given real index.
 */
template<typename Scalar>
Scalar bilinear( const hector_math::GridMap<Scalar> &map, const MapRealIndex &index )
{
  return bilinear<Scalar>( map, index, []( const Scalar &val ) { return val; } );
}

template<typename Scalar, typename DataType, typename Fn>
#if ( ( defined( _MSVC_LANG ) && _MSVC_LANG >= 201402L ) || __cplusplus >= 201402L )
auto bilinear( const hector_math::GridMap<DataType> &map, const MapRealIndex &index, const Fn &&fn )
#else
Scalar bilinear( const hector_math::GridMap<DataType> &elevation, const MapRealIndex &index,
                 const Fn &&fn )
#endif
{
  assert( 0 <= index.row && index.row < map.rows() && "Index was not within elevation bounds" );
  assert( 0 <= index.col && index.col < map.cols() && "Index was not within elevation bounds" );
  // Move indexes so that we are in a (0, 0) to (1, 1) grid
  const Eigen::Index xl = std::floor( index.row ), xu = std::ceil( index.row );
  const Eigen::Index yl = std::floor( index.col ), yu = std::ceil( index.col );
  const Scalar tx = index.row - xl, ty = index.col - yl;
  const auto &xl_yl = fn( map( xl, yl ) ), xl_yu = fn( map( xl, yu ) );
  const auto &xu_yl = fn( map( xu, yl ) ), xu_yu = fn( map( xu, yu ) );
  return ( 1 - tx ) * ( ( 1 - ty ) * xl_yl + ty * xl_yu ) + tx * ( ( 1 - ty ) * xu_yl + ty * xu_yu );
}

} // namespace interpolation
} // namespace map_bag

#endif // MAP_BAG_INTERPOLATION_HPP
