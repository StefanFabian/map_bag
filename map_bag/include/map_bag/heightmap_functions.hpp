//
// Created by Stefan Fabian on 05.06.19.
//

#ifndef MAP_BAG_HEIGHTMAP_FUNCTIONS_HPP
#define MAP_BAG_HEIGHTMAP_FUNCTIONS_HPP

#include "hector_math/types.h"

namespace map_bag
{
namespace math
{
/*!
 * Computes the mean of an Eigen::DenseBase object ignoring NaNs.
 * @return The mean of all non-NaN fields.
 */
template<typename Scalar, typename Derived>
inline Scalar robustMean( const Eigen::DenseBase<Derived> &d )
{
  Scalar sum = 0;
  long count = 0;
  for ( Eigen::Index y = 0; y < d.cols(); ++y ) {
    for ( Eigen::Index x = 0; x < d.rows(); ++x ) {
      Scalar value = d( x, y );
      if ( std::isnan( value ) )
        continue;
      sum += value;
      ++count;
    }
  }
  if ( count == 0 )
    return 0;
  return sum / count;
}
} // namespace math
} // namespace map_bag

#endif // MAP_BAG_HEIGHTMAP_FUNCTIONS_HPP
