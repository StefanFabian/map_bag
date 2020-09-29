//
// Created by stefan on 11.10.24.
//

#include "map_bag/math/statistics.hpp"

namespace map_bag
{

double percentageKnown( const hector_math::GridMapf &map )
{
  long known = 0;
  for ( Eigen::Index col = 0; col < map.cols(); ++col ) {
    for ( Eigen::Index row = 0; row < map.rows(); ++row ) {
      if ( !map_bag::IsUnknownValue( map( row, col ) ) ) {
        ++known;
      }
    }
  }
  return static_cast<double>( known ) / static_cast<double>( map.rows() * map.cols() );
}

double percentageKnown( const Map &map ) { return percentageKnown( map.elevation() ); }

double stableMean( const hector_math::GridMapf &map )
{
  double mean = 0;
  long known = 0;
  for ( Eigen::Index col = 0; col < map.cols(); ++col ) {
    for ( Eigen::Index row = 0; row < map.rows(); ++row ) {
      if ( !map_bag::IsUnknownValue( map( row, col ) ) ) {
        mean += map( row, col );
        ++known;
      }
    }
  }
  return known > 0 ? mean / static_cast<double>( known ) : map_bag::UnknownValue;
}

} // namespace map_bag
