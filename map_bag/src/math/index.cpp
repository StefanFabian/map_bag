#include "map_bag/math/index.hpp"

#include "map_bag/map.hpp"

using namespace hector_math;

namespace map_bag::math
{

hector_math::Vector2d snapToCellCenter( const hector_math::Vector2d &origin, double resolution )
{
  // Cell centers are at (r/2, r/2) + i * (r, 0) + j * (0, r) where r is the resolution
  return { ( 0.5 + std::floor( origin.x() / resolution ) ) * resolution,
           ( 0.5 + std::floor( origin.y() / resolution ) ) * resolution };
}

hector_math::Vector2d snapBlockOriginToCellGrid( const hector_math::Vector2d &origin,
                                                 Eigen::Index rows, Eigen::Index cols,
                                                 double resolution )
{
  // Snap origin to resolution grid: cell corners should be at (0, 0) + i * (r, 0) + j * (0, r)
  // Origin may be either on cell border or in cell center depending on even or odd number of cells
  return hector_math::Vector2d(
      rows % 2 == 1 ? ( std::round( origin.x() / resolution - 0.5 ) + 0.5 ) * resolution
                    : std::round( origin.x() / resolution ) * resolution,
      cols % 2 == 1 ? ( std::round( origin.y() / resolution - 0.5 ) + 0.5 ) * resolution
                    : std::round( origin.y() / resolution ) * resolution );
}

MapRealIndex scaleIndex( MapRealIndex index, Eigen::Index rows_in, Eigen::Index cols_in,
                         double resolution_in, Eigen::Index rows_out, Eigen::Index cols_out,
                         double resolution_out )
{
  Vector2d coord =
      indexToCoordinate( Vector2d::Zero(), rows_in, cols_in, index.row, index.col, resolution_in );
  MapRealIndex result;
  coordinateToIndex( Vector2d::Zero(), rows_out, cols_out, coord, result.row, result.col,
                     resolution_out );
  return result;
}

MapIndex scaleIndex( MapIndex index, Eigen::Index rows_in, Eigen::Index cols_in, double resolution_in,
                     Eigen::Index rows_out, Eigen::Index cols_out, double resolution_out )
{
  Vector2d coord =
      indexToCoordinate( Vector2d::Zero(), rows_in, cols_in, index.row, index.col, resolution_in );
  MapIndex result;
  coordinateToIndex( Vector2d::Zero(), rows_out, cols_out, coord, result.row, result.col,
                     resolution_out );
  return result;
}

std::tuple<Eigen::Index, Eigen::Index> scaleMapSize( Eigen::Index rows_in, Eigen::Index cols_in,
                                                     double resolution_in, double resolution_out )
{
  const double multiplier = resolution_in / resolution_out;
  return { static_cast<Eigen::Index>( std::ceil( rows_in * multiplier - 1E-12 ) ),
           static_cast<Eigen::Index>( std::ceil( cols_in * multiplier - 1E-12 ) ) };
}

hector_math::Vector2d indexToCoordinate( const hector_math::Vector2d &map_origin, Eigen::Index rows,
                                         Eigen::Index cols, double row, double col, double resolution )
{
  // The -1 is to get the center of the cell (same as +0.5)
  // Example elevation is (rows, cols) = (4, 5) with resolution = 1 and origin = (-1, -1.5) [see README.md]
  // For row = 2, col = 1 (note the 0 indexing) this should return (-0.5, -2.5):
  // (1 - (4 - 1) / 2, 2 - (5 - 1) / 2) + (-1, -1.5) -> (-0.5, 0) + (-1, -1.5) -> (-1.5, -1.5)
  return { ( row - ( rows - 1 ) / 2.0 ) * resolution + map_origin.x(),
           ( col - ( cols - 1 ) / 2.0 ) * resolution + map_origin.y() };
}

hector_math::Vector3d indexToCoordinate( const hector_math::Vector3d &map_origin, Eigen::Index rows,
                                         Eigen::Index cols, double row, double col,
                                         double resolution, double gradient_x, double gradient_y )
{
  const double diff_x = ( row - ( rows - 1 ) / 2.0 ) * resolution;
  const double diff_y = ( col - ( cols - 1 ) / 2.0 ) * resolution;
  return { diff_x + map_origin.x(), diff_y + map_origin.y(),
           map_origin.z() + diff_x * gradient_x + diff_y * gradient_y };
}

hector_math::Vector3d indexToCoordinate3D( const hector_math::Vector3d &map_origin, Eigen::Index rows,
                                           Eigen::Index cols, Eigen::Index layers, const double row,
                                           double col, double layer, double resolution )
{
  const double diff_x = ( row - ( rows - 1 ) / 2.0 ) * resolution;
  const double diff_y = ( col - ( cols - 1 ) / 2.0 ) * resolution;
  // Z is not snapped, hence we have to do that
  double snapped_z = layers % 2 == 1
                         ? std::round( map_origin.z() / resolution ) * resolution
                         : ( std::round( map_origin.z() / resolution + 0.5 ) - 0.5 ) * resolution;
  const double diff_z = ( layer - ( layers - 1 ) / 2.0 ) * resolution;
  return { diff_x + map_origin.x(), diff_y + map_origin.y(), diff_z + snapped_z };
}

bool coordinateToIndex( const hector_math::Vector2d &map_origin, const Eigen::Index rows,
                        const Eigen::Index cols, const hector_math::Vector2d &coord, double &row,
                        double &col, const double resolution )
{
  // Example elevation is (rows, cols) = (4, 5) with resolution = 1 and origin = (-1, -1.5) [see README.md]
  // For x = 0.1, y = -1.1, we expect row = 2.6, col = 2.4 (an index is always in the center of a cell):
  // ((0.1 - (-1)) / 1, (-1.1 - (-1.5)) / 1) + ((4 - 1) / 2, (5 - 1) / 2) -> (1.1, 0.4) + (1.5, 2) -> (2.6, 2.4)
  row = ( coord.x() - map_origin.x() ) / resolution + static_cast<double>( rows - 1 ) / 2.0;
  col = ( coord.y() - map_origin.y() ) / resolution + static_cast<double>( cols - 1 ) / 2.0;
  row -= std::copysign( 1E-12, row ); // to avoid rounding issues when exactly on border
  col -= std::copysign( 1E-12, col );
  return std::round( row ) >= 0 && std::round( row ) < static_cast<double>( rows ) &&
         std::round( col ) >= 0 && std::round( col ) < static_cast<double>( cols );
}

bool coordinateToIndex( const hector_math::Vector2d &map_origin, const Eigen::Index rows,
                        const Eigen::Index cols, const hector_math::Vector2d &coord,
                        Eigen::Index &row, Eigen::Index &col, const double resolution )
{
  double drow;
  double dcol;
  coordinateToIndex( map_origin, rows, cols, coord, drow, dcol, resolution );
  row = static_cast<Eigen::Index>( std::round( drow ) );
  col = static_cast<Eigen::Index>( std::round( dcol ) );
  return row >= 0 && row < rows && col >= 0 && col < cols;
}

bool coordinateToIndex3D( const hector_math::Vector3d &map_origin, Eigen::Index rows,
                          Eigen::Index cols, Eigen::Index layers, const hector_math::Vector3d &coord,
                          double &row, double &col, double &layer, double resolution )
{
  coordinateToIndex( map_origin.topRows<2>(), rows, cols, coord.topRows<2>(), row, col, resolution );
  // Z is not snapped, hence we have to do that
  double snapped_z = layers % 2 == 1
                         ? std::round( map_origin.z() / resolution ) * resolution
                         : ( std::round( map_origin.z() / resolution - 0.5 ) + 0.5 ) * resolution;
  layer = ( coord.z() - snapped_z ) / resolution + ( layers - 1 ) / 2.0;
  return 0 <= row && row < rows && 0 <= col && col < cols && 0 <= layer && layer < layers;
}

bool coordinateToIndex3D( const hector_math::Vector3d &map_origin, Eigen::Index rows,
                          Eigen::Index cols, Eigen::Index layers,
                          const hector_math::Vector3d &coord, Eigen::Index &row, Eigen::Index &col,
                          Eigen::Index &layer, double resolution )
{
  double drow;
  double dcol;
  double dlayer;
  coordinateToIndex3D( map_origin, rows, cols, layers, coord, drow, dcol, dlayer, resolution );
  row = static_cast<Eigen::Index>( std::round( drow ) );
  col = static_cast<Eigen::Index>( std::round( dcol ) );
  layer = static_cast<Eigen::Index>( std::round( dlayer ) );
  return 0 <= row && row < rows && 0 <= col && col < cols && 0 <= layer && layer < layers;
}

MapIndex computeOffset( const Vector2d &src_origin, Eigen::Index src_rows, Eigen::Index src_cols,
                        const Vector2d &dst_origin, Eigen::Index dst_rows, Eigen::Index dst_cols,
                        double resolution )
{
  // TODO: Could be optimized
  const hector_math::Vector2d coordinate =
      indexToCoordinate( src_origin, src_rows, src_cols, 0, 0, resolution );
  MapIndex result;
  coordinateToIndex( dst_origin, dst_rows, dst_cols, coordinate, result.row, result.col, resolution );
  return result;
}

MapIndex computeOffset( const Map &src, const Map &dst )
{
  assert( src.resolution() == dst.resolution() && "Maps must have the same resolution" );
  return computeOffset( src.origin().topRows<2>(), src.rows(), src.cols(),
                        dst.origin().topRows<2>(), dst.rows(), dst.cols(), src.resolution() );
}

hector_math::BlockIndices blockCoordinatesToIndices( const hector_math::Vector2d &o,
                                                     Eigen::Index rows, Eigen::Index cols,
                                                     const hector_math::Pointd &min,
                                                     const hector_math::Pointd &max,
                                                     double resolution )
{
  auto min_row = static_cast<Eigen::Index>(
      std::round( ( min.x() - o.x() ) / resolution + ( rows - 1 ) / 2.0 + 1E-12 ) );
  auto min_col = static_cast<Eigen::Index>(
      std::round( ( min.y() - o.y() ) / resolution + ( cols - 1 ) / 2.0 + 1E-12 ) );
  auto max_row = static_cast<Eigen::Index>(
      std::round( ( max.x() - o.x() ) / resolution + ( rows - 1 ) / 2.0 - 1E-12 ) );
  auto max_col = static_cast<Eigen::Index>(
      std::round( ( max.y() - o.y() ) / resolution + ( cols - 1 ) / 2.0 - 1E-12 ) );
  return { min_row, min_col, max_row - min_row + 1, max_col - min_col + 1 };
}

hector_math::BlockIndices
blockCoordinatesToIndices( const hector_math::Vector2d &map_origin, const Eigen::Index rows,
                           const Eigen::Index cols, const hector_math::Vector2d &block_origin,
                           const Eigen::Index block_rows, const Eigen::Index block_cols,
                           const double resolution )
{
  const auto x0 = static_cast<Eigen::Index>(
      std::round( ( block_origin.x() - map_origin.x() ) / resolution +
                  static_cast<double>( rows - block_rows ) / 2.0 + 1E-9 ) );
  const auto y0 = static_cast<Eigen::Index>(
      std::round( ( block_origin.y() - map_origin.y() ) / resolution +
                  static_cast<double>( cols - block_cols ) / 2.0 + 1E-9 ) );
  return { x0, y0, block_rows, block_cols };
}

MapRealIndex moveIndex( const MapRealIndex &in, const hector_math::Vector2<double> &offset,
                        const double resolution )
{
  MapRealIndex result = in;
  result.row += offset.x() / resolution;
  result.col += offset.y() / resolution;
  return result;
}

hector_math::BlockIndices scaleBlockToResolution( const hector_math::BlockIndices &block,
                                                  int source_rf, int target_rf,
                                                  Eigen::Index target_rows, Eigen::Index target_cols )
{
  if ( source_rf == target_rf )
    return block;
  // Convert to base resolution (rf=1) coordinate space
  Eigen::Index base_x0 = block.x0 * source_rf;
  Eigen::Index base_y0 = block.y0 * source_rf;
  Eigen::Index base_x_end = ( block.x0 + block.rows ) * source_rf;
  Eigen::Index base_y_end = ( block.y0 + block.cols ) * source_rf;
  // Convert to target resolution (floor start, ceil end)
  Eigen::Index x0 = base_x0 / target_rf;
  Eigen::Index y0 = base_y0 / target_rf;
  Eigen::Index x_end = ( base_x_end + target_rf - 1 ) / target_rf;
  Eigen::Index y_end = ( base_y_end + target_rf - 1 ) / target_rf;
  // Clamp to target layer dimensions
  x0 = std::max<Eigen::Index>( x0, 0 );
  y0 = std::max<Eigen::Index>( y0, 0 );
  x_end = std::min( x_end, target_rows );
  y_end = std::min( y_end, target_cols );
  return { x0, y0, x_end - x0, y_end - y0 };
}

} // namespace map_bag::math
