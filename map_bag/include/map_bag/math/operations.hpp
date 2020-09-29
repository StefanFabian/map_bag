//
// Created by stefan on 06.12.24.
//

#ifndef MAP_BAG_OPERATIONS_HPP
#define MAP_BAG_OPERATIONS_HPP

#include "map_bag/map.hpp"

namespace map_bag
{

/*!
 * Writes the known values of the right-hand side to the left-hand side.
 * Known values are all values that are not equal to UnknownValue (where IsUnknownValue returns false).
 */
template<typename DerivedLHS, typename DerivedRHS>
void assignKnown( Eigen::DenseBase<DerivedLHS> &lhs, const Eigen::DenseBase<DerivedRHS> &rhs )
{
  assert( lhs.rows() == rhs.rows() && lhs.cols() == rhs.cols() );
  for ( Eigen::Index col = 0; col < rhs.cols(); ++col ) {
    for ( Eigen::Index row = 0; row < rhs.rows(); ++row ) {
      auto &lhs_value = lhs( row, col );
      const auto &rhs_value = rhs( row, col );
      lhs_value = IsUnknownValue( rhs_value ) ? lhs_value : rhs_value;
    }
  }
}

// @copydoc assignKnown( Eigen::DenseBase<DerivedLHS> &, const Eigen::DenseBase<DerivedRHS> & )
template<typename DerivedLHS, typename DerivedRHS>
void assignKnown( Eigen::DenseBase<DerivedLHS> &&lhs, const Eigen::DenseBase<DerivedRHS> &rhs )
{
  assert( lhs.rows() == rhs.rows() && lhs.cols() == rhs.cols() );
  for ( Eigen::Index col = 0; col < rhs.cols(); ++col ) {
    for ( Eigen::Index row = 0; row < rhs.rows(); ++row ) {
      auto &lhs_value = lhs( row, col );
      const auto &rhs_value = rhs( row, col );
      lhs_value = IsUnknownValue( rhs_value ) ? lhs_value : rhs_value;
    }
  }
}

struct Coverage {
  double area = 0;
  double percentage_known = 0;
};

//! Computes the coverage of known values in the grid.
//! The area estimates the fraction of the grid enclosed by known values using a column sweep
//! with trapezoid interpolation between the vertical extents of consecutive known columns.
//! percentage_known is the fraction of individual cells that are known.
inline Coverage computeCoverage( const hector_math::GridMapf &map )
{
  if ( map.size() == 0 ) {
    return {};
  }

  int count_known = 0;
  double area = 0;
  Eigen::Index prev_col = -1;
  double prev_height = 0;

  for ( Eigen::Index col = 0; col < map.cols(); ++col ) {
    Eigen::Index min_row = map.rows();
    Eigen::Index max_row = 0;
    for ( Eigen::Index row = 0; row < map.rows(); ++row ) {
      if ( map_bag::IsUnknownValue( map( row, col ) ) ) {
        continue;
      }
      ++count_known;
      min_row = std::min( min_row, row );
      max_row = std::max( max_row, row );
    }
    if ( max_row < min_row ) {
      continue;
    }

    const double height = static_cast<double>( max_row - min_row + 1 );
    if ( prev_col < 0 ) {
      area += height;
    } else {
      area += static_cast<double>( col - prev_col ) * ( prev_height + height ) / 2.0;
    }
    prev_col = col;
    prev_height = height;
  }

  Coverage result;
  result.percentage_known = static_cast<double>( count_known ) / static_cast<double>( map.size() );
  result.area = area / static_cast<double>( map.size() );
  return result;
}

inline double getPlaneZAt( const hector_math::Vector3d &origin, double gradient_x,
                           double gradient_y, const hector_math::Vector2d &location )
{
  const auto &diff = location - origin.head<2>();
  return origin.z() + diff.x() * gradient_x + diff.y() * gradient_y;
}

} // namespace map_bag

#endif // MAP_BAG_OPERATIONS_HPP
