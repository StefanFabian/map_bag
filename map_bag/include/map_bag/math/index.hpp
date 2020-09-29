//
// Created by stefan on 24.02.23.
//

#ifndef MAP_BAG_INDEX_HPP
#define MAP_BAG_INDEX_HPP

#include "map_bag/_internal/defs.hpp"

#include <cmath>
#include <hector_math/types.h>
#include <tuple>

namespace map_bag
{
class Map;
struct MapRealIndex;

//! Represents the location of a cell in a Map.
//! Only valid as long as the Map is not resized.
struct MapIndex {
  Eigen::Index row = 0;
  Eigen::Index col = 0;

  MapIndex( Eigen::Index row = 0, Eigen::Index col = 0 ) : row( row ), col( col ) { }

  operator MapRealIndex() const; // NOLINT(google-explicit-constructor)

  hector_math::Vector2<Eigen::Index> toVector() const noexcept { return { row, col }; }

  Eigen::Index manhattanDistance( const MapIndex &other ) const
  {
    return std::abs( row - other.row ) + std::abs( col - other.col );
  }

  friend bool operator==( const MapIndex &lhs, const MapIndex &rhs )
  {
    return std::tie( lhs.row, lhs.col ) == std::tie( rhs.row, rhs.col );
  }

  friend bool operator!=( const MapIndex &lhs, const MapIndex &rhs ) { return !( lhs == rhs ); }

  friend bool operator<( const MapIndex &lhs, const MapIndex &rhs )
  {
    return std::tie( lhs.row, lhs.col ) < std::tie( rhs.row, rhs.col );
  }
};

struct Map3DIndex {
  Eigen::Index row = 0;
  Eigen::Index col = 0;
  Eigen::Index layer = 0;

  operator MapIndex() const { return MapIndex( row, col ); } // NOLINT(google-explicit-constructor)

  friend bool operator==( const Map3DIndex &lhs, const Map3DIndex &rhs )
  {
    return std::tie( lhs.row, lhs.col, lhs.layer ) == std::tie( rhs.row, rhs.col, rhs.layer );
  }

  friend bool operator!=( const Map3DIndex &lhs, const Map3DIndex &rhs ) { return !( lhs == rhs ); }

  friend bool operator<( const Map3DIndex &lhs, const Map3DIndex &rhs )
  {
    return std::tie( lhs.row, lhs.col, lhs.layer ) < std::tie( rhs.row, rhs.col, rhs.layer );
  }
};

//! Represents the location of a cell in a Map with sub-cell accuracy.
//! Only valid as long as the Map is not resized.
struct MapRealIndex {
  double row = 0;
  double col = 0;

  MapRealIndex( double row = 0, double col = 0 ) : row( row ), col( col ) { }

  operator MapIndex() const // NOLINT(google-explicit-constructor)
  {
    return { static_cast<Eigen::Index>( std::round( row ) ),
             static_cast<Eigen::Index>( std::round( col ) ) };
  }

  friend bool operator==( const MapRealIndex &lhs, const MapRealIndex &rhs )
  {
    return std::abs( lhs.row - rhs.row ) < 1E-9 && std::abs( lhs.col - rhs.col ) < 1E-9;
  }

  friend bool operator!=( const MapRealIndex &lhs, const MapRealIndex &rhs )
  {
    return !( lhs == rhs );
  }

  friend bool operator<( const MapRealIndex &lhs, const MapRealIndex &rhs )
  {
    if ( lhs.row < rhs.row - 1E-9 )
      return true;
    if ( lhs.row > rhs.row + 1E-9 )
      return false;
    return lhs.col < rhs.col - 1E-9;
  }

  hector_math::Vector2d toVector() const { return { row, col }; }
};

inline MapIndex::operator MapRealIndex() const
{
  return MapRealIndex( static_cast<double>( row ), static_cast<double>( col ) );
}

struct MapBagRealIndex;

//! Represents a value cell in the MapBag. Valid only as long as the Map is not resized and the
//!   index of the Map in the MapBag doesn't change.
struct MapBagIndex {
  map_id_t map_id;
  MapIndex index;

  operator MapBagRealIndex() const; // NOLINT(google-explicit-constructor)

  friend bool operator==( const MapBagIndex &lhs, const MapBagIndex &rhs )
  {
    return std::tie( lhs.map_id, lhs.index ) == std::tie( rhs.map_id, rhs.index );
  }

  friend bool operator!=( const MapBagIndex &lhs, const MapBagIndex &rhs )
  {
    return !( lhs == rhs );
  }

  friend bool operator<( const MapBagIndex &lhs, const MapBagIndex &rhs )
  {
    return std::tie( lhs.map_id, lhs.index ) < std::tie( rhs.map_id, rhs.index );
  }
};

struct MapBag3DIndex {
  map_id_t map_id;
  Map3DIndex index;

  operator MapBagIndex() const // NOLINT(google-explicit-constructor)
  {
    return { map_id, (MapIndex)index };
  }

  friend bool operator==( const MapBag3DIndex &lhs, const MapBag3DIndex &rhs )
  {
    return std::tie( lhs.map_id, lhs.index ) == std::tie( rhs.map_id, rhs.index );
  }

  friend bool operator!=( const MapBag3DIndex &lhs, const MapBag3DIndex &rhs )
  {
    return !( lhs == rhs );
  }

  friend bool operator<( const MapBag3DIndex &lhs, const MapBag3DIndex &rhs )
  {
    return std::tie( lhs.map_id, lhs.index ) < std::tie( rhs.map_id, rhs.index );
  }
};

//! Represents a value cell in the MapBag. Valid only as long as the Map is not resized and the
//!   index of the Map in the MapBag doesn't change.
struct MapBagRealIndex {
  map_id_t map_id;
  MapRealIndex index;

  operator MapBagIndex() const // NOLINT(google-explicit-constructor)
  {
    return { .map_id = map_id, .index = MapIndex( index ) };
  }

  friend bool operator==( const MapBagRealIndex &lhs, const MapBagRealIndex &rhs )
  {
    return std::tie( lhs.map_id, lhs.index ) == std::tie( rhs.map_id, rhs.index );
  }

  friend bool operator!=( const MapBagRealIndex &lhs, const MapBagRealIndex &rhs )
  {
    return !( lhs == rhs );
  }

  friend bool operator<( const MapBagRealIndex &lhs, const MapBagRealIndex &rhs )
  {
    return std::tie( lhs.map_id, lhs.index ) < std::tie( rhs.map_id, rhs.index );
  }
};

inline MapBagIndex::operator MapBagRealIndex() const
{
  return { .map_id = map_id, .index = index };
}

namespace math
{

/*!
 * @brief Snaps a coordinate to the center of the cell it is in.
 * @param origin The origin of the elevation.
 * @param resolution The resolution of the elevation.
 * @return The coordinate of the center of the cell the input coordinate is in.
 */
hector_math::Vector2d snapToCellCenter( const hector_math::Vector2d &origin, double resolution );

/*!
 * @brief Snaps the origin of a block to the cell grid such that each cell in the block is aligned
 *   with the grid.
 * Cell corners should be at (0, 0) + i * (r, 0) + j * (0, r)
 * Origin may be either on cell border or in cell center depending on even or odd number of cells
 * @param origin The origin of the block.
 * @param rows The number of rows in the block.
 * @param cols The number of columns in the block.
 * @param resolution The resolution of the block.
 * @return The origin of the block such that each cell in the block is aligned with the grid.
 */
hector_math::Vector2d snapBlockOriginToCellGrid( const hector_math::Vector2d &origin,
                                                 Eigen::Index rows, Eigen::Index cols,
                                                 double resolution );

/*!
 * Scales the index for a elevation with the same origin but a different resolution.
 * @param index The index in the source elevation.
 * @param rows_in The number of rows in the source elevation.
 * @param cols_in The number of cols in the source elevation.
 * @param resolution_in The resolution of the source elevation.
 * @param rows_out The number of rows in the target elevation.
 * @param cols_out The number of cols in the target elevation.
 * @param resolution_out The resolution of the target elevation.
 * @return The row and column in the target map that are equivalent in the coordinate space to the row and column in the source elevation
 */
MapRealIndex scaleIndex( MapRealIndex index, Eigen::Index rows_in, Eigen::Index cols_in,
                         double resolution_in, Eigen::Index rows_out, Eigen::Index cols_out,
                         double resolution_out );

/*!
 * Overload that scales integer index and returns closest integer indices.
 * @return The row and column in the target map that are closest in the coordinate space to the row and column in the source elevation
 */
MapIndex scaleIndex( MapIndex index, Eigen::Index rows_in, Eigen::Index cols_in, double resolution_in,
                     Eigen::Index rows_out, Eigen::Index cols_out, double resolution_out );

/*!
 * @brief Computes the grid dimensions when changing from one resolution to another.
 * @return A tuple of (rows, cols) for the target resolution.
 */
std::tuple<Eigen::Index, Eigen::Index> scaleMapSize( Eigen::Index rows_in, Eigen::Index cols_in,
                                                     double resolution_in, double resolution_out );

hector_math::Vector2d indexToCoordinate( const hector_math::Vector2d &map_origin, Eigen::Index rows,
                                         Eigen::Index cols, double row, double col,
                                         double resolution );

hector_math::Vector3d indexToCoordinate( const hector_math::Vector3d &map_origin, Eigen::Index rows,
                                         Eigen::Index cols, double row, double col,
                                         double resolution, double gradient_x, double gradient_y );

hector_math::Vector3d indexToCoordinate3D( const hector_math::Vector3d &map_origin,
                                           Eigen::Index rows, Eigen::Index cols, Eigen::Index layers,
                                           double row, double col, double layer, double resolution );

bool coordinateToIndex( const hector_math::Vector2d &map_origin, Eigen::Index rows,
                        Eigen::Index cols, const hector_math::Vector2d &coord, double &row,
                        double &col, double resolution );

bool coordinateToIndex( const hector_math::Vector2d &map_origin, Eigen::Index rows,
                        Eigen::Index cols, const hector_math::Vector2d &coord, Eigen::Index &row,
                        Eigen::Index &col, double resolution );

bool coordinateToIndex3D( const hector_math::Vector3d &map_origin, Eigen::Index rows,
                          Eigen::Index cols, Eigen::Index layers, const hector_math::Vector3d &coord,
                          double &row, double &col, double &layer, double resolution );

bool coordinateToIndex3D( const hector_math::Vector3d &map_origin, Eigen::Index rows,
                          Eigen::Index cols, Eigen::Index layers,
                          const hector_math::Vector3d &coord, Eigen::Index &row, Eigen::Index &col,
                          Eigen::Index &layer, double resolution );

/**
 * @brief Computes the index offset from one elevation to another.
 *
 * @param src_origin The origin of the source elevation.
 * @param src_rows The number of rows in the source elevation.
 * @param src_cols The number of columns in the source elevation.
 * @param dst_origin The origin of the destination elevation.
 * @param dst_rows The number of rows in the destination elevation.
 * @param dst_cols The number of columns in the destination elevation.
 * @param resolution The resolution of the layers.
 * @return MapIndex The offset / the location of index (0, 0) in the src elevation in the dst map
 */
MapIndex computeOffset( const hector_math::Vector2d &src_origin, Eigen::Index src_rows,
                        Eigen::Index src_cols, const hector_math::Vector2d &dst_origin,
                        Eigen::Index dst_rows, Eigen::Index dst_cols, double resolution );

//! @brief Computes the index offset (where the index (0, 0) of the src map is in the dst elevation).
MapIndex computeOffset( const Map &src, const Map &dst );

hector_math::BlockIndices blockCoordinatesToIndices( const hector_math::Vector2d &o,
                                                     Eigen::Index rows, Eigen::Index cols,
                                                     const hector_math::Pointd &min,
                                                     const hector_math::Pointd &max,
                                                     double resolution );

hector_math::BlockIndices blockCoordinatesToIndices( const hector_math::Vector2d &map_origin,
                                                     Eigen::Index rows, Eigen::Index cols,
                                                     const hector_math::Vector2d &block_origin,
                                                     Eigen::Index block_rows,
                                                     Eigen::Index block_cols, double resolution );

MapRealIndex moveIndex( const MapRealIndex &in, const hector_math::Vector2<double> &offset,
                        double resolution );

/*!
 * @brief Converts a BlockIndices from one resolution factor's coordinate space to another's.
 *
 * Scales through base resolution as intermediate: first expands to base resolution (multiply by
 * source_rf), then contracts to target resolution (divide by target_rf). Uses floor for start
 * indices and ceil for end indices to ensure the target block covers the full affected area.
 * Result is clamped to the target layer's dimensions.
 *
 * @param block The block in the source resolution factor's coordinate space.
 * @param source_rf The resolution factor of the source layer.
 * @param target_rf The resolution factor of the target layer.
 * @param target_rows The number of rows in the target layer.
 * @param target_cols The number of columns in the target layer.
 */
hector_math::BlockIndices scaleBlockToResolution( const hector_math::BlockIndices &block,
                                                  int source_rf, int target_rf,
                                                  Eigen::Index target_rows,
                                                  Eigen::Index target_cols );
} // namespace math
} // namespace map_bag

template<>
struct std::hash<map_bag::MapIndex> {
  static constexpr Eigen::Index cantor( Eigen::Index a, Eigen::Index b ) noexcept
  {
    return ( a + b + 1 ) * ( a + b ) / 2 + b;
  }

  std::size_t operator()( const map_bag::MapIndex &index ) const noexcept
  {
    return cantor( index.row, index.col );
  }
};

template<>
struct std::hash<map_bag::MapRealIndex> {
  std::size_t operator()( const map_bag::MapRealIndex &index ) const noexcept
  {
    return std::hash<double>()( index.row ) ^ std::hash<double>()( index.col );
  }
};

#endif // MAP_BAG_INDEX_HPP
