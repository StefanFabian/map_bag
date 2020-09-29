//
// Created by stefan on 22.08.24.
//

#include "map_bag/integrators/heightmap_integrator.hpp"

#include "map_bag/_internal/exceptions.hpp"
#include "map_bag/edit/map_bag_writer.hpp"
#include "map_bag/heightmap_functions.hpp"
#include <hector_math/map_operations/fit_plane.h>

namespace map_bag
{
namespace integrators
{

namespace impl
{

Map::SharedPtr createSubmap( const MapBagWriter::UniquePtr &writer, const double resolution,
                             const hector_math::Vector2d &position,
                             const hector_math::GridMapf &block )
{
  const double w_block_size_x = block.rows() * resolution;
  const double w_block_size_y = block.cols() * resolution;
  const double w_block_size_x_2 = w_block_size_x / 2;
  const double w_block_size_y_2 = w_block_size_y / 2;
  float mean_z = math::robustMean<float>( block );

  float alpha;
  float beta;
  hector_math::PlaneEstimationResult plane = hector_math::fitPlaneXY( block );
  alpha = plane.gradient_x;
  beta = plane.gradient_y;
  const double x_min = position.x() - w_block_size_x_2, y_min = position.y() - w_block_size_y_2;
  const double x_max = position.x() + w_block_size_x_2, y_max = position.y() + w_block_size_y_2;

  const double x_center = ( x_min + x_max ) / 2;
  const double y_center = ( y_min + y_max ) / 2;
  const double z_center =
      mean_z + ( x_center - position.x() ) * alpha + ( y_center - position.y() ) * beta;
  hector_math::Vector3d center( x_center, y_center, z_center );
  auto submap = std::make_shared<Map>(
      hector_math::GridMap<float>::Constant(
          static_cast<Eigen::Index>( std::round( ( x_max - x_min ) / resolution ) ),
          static_cast<Eigen::Index>( std::round( ( y_max - y_min ) / resolution ) ), UnknownValue ),
      center, resolution, writer->mapBag()->frame(), alpha, beta );
  writer->addMap( submap );
  hector_math::BlockIndices patch_indices =
      math::blockCoordinatesToIndices( submap->origin2D(), submap->rows(), submap->cols(),
                                       center.topRows<2>(), block.rows(), block.cols(), resolution );
  // if block goes out of bounds, correct it. This may happen due to misalignment of the heightmap
  if ( patch_indices.x0 < 0 )
    patch_indices.x0 = 0;
  else if ( patch_indices.x0 + patch_indices.rows >= submap->rows() )
    patch_indices.x0 = submap->rows() - patch_indices.rows;
  if ( patch_indices.y0 < 0 )
    patch_indices.y0 = 0;
  else if ( patch_indices.y0 + patch_indices.cols >= submap->cols() )
    patch_indices.y0 = submap->cols() - patch_indices.cols;

  writer->getWriterForMap( submap )
      .getLayer( "elevation" )
      .map()
      .block( patch_indices.x0, patch_indices.y0, patch_indices.rows, patch_indices.cols ) = block;
  return submap;
}
} // namespace impl

void HeightmapIntegrator::integrate( const HeightmapRef::ConstSharedPtr &heightmap,
                                     IntegratorMode mode )
{
  using namespace impl;
  using namespace map_bag::math;
  const double resolution = map_->resolution();
  if ( std::abs( heightmap->resolution() - resolution ) > 1E-4 ) {
    throw ResolutionError(
        "Resolution of heightmaps differs. Integration of different resolutions is not "
        "implemented." );
  }
  if ( !heightmap->frame().empty() && heightmap->frame() != map_->frame() ) {
    throw FrameError( "Tried to integrate a heightmap in frame '" + heightmap->frame() +
                      "' into elevation in frame '" + map_->frame() +
                      "'. "
                      "Maybe you wanted to use the tf2_heightmap_integrator?" );
  }
  // Get heightmap origin in elevation frame
  hector_math::Vector2d hm_pos = heightmap->origin2D();

  // Update elevation
  auto hm = heightmap->elevation();
  hector_math::Vector2<Eigen::Index> hm_size;
  hm_size << hm.rows(), hm.cols();

  MapBagWriter::UniquePtr writer = map_->lockForWrite();
  if ( map_->empty() ) {
    createSubmap( writer, resolution, hm_pos, hm );
    return;
  }
  if ( !settings_.force_single_map ) {
    throw std::invalid_argument(
        "Multiple submaps aren't supported yet! Parameter force_single_map set to true." );
  }
  Map::SharedPtr map = map_->begin()->second;
  hector_math::BlockIndices block_indices = blockCoordinatesToIndices(
      map->origin2D(), map->rows(), map->cols(), hm_pos, hm_size.x(), hm_size.y(), resolution );
  Eigen::Index start_row = block_indices.x0;
  Eigen::Index start_col = block_indices.y0;
  if ( start_row < 0 || start_col < 0 || start_row + hm_size.x() > map->rows() ||
       start_col + hm_size.y() > map->cols() ) {
    writer->getWriterForMap( map ).resizeToFit( start_row, start_col, hm_size.x(), hm_size.y() );
  }
  const auto &source = hm;
  auto &&target = writer->getWriterForMap( map )
                      .getLayer( "elevation" )
                      .block( start_row, start_col, hm_size.x(), hm_size.y() );
  Eigen::Index rows = target.rows();
  Eigen::Index cols = target.cols();
  switch ( mode ) {
  case IntegratorMode::All:
    target = source;
    break;
  case IntegratorMode::TargetUnknown:
    for ( Eigen::Index col = 0; col < cols; ++col ) {
      for ( Eigen::Index row = 0; row < rows; ++row ) {
        float &target_value = target( row, col );
        if ( !IsUnknownValue( target_value ) )
          continue;
        target_value = source( row, col );
      }
    }
    break;
  case IntegratorMode::SourceKnown:
    for ( Eigen::Index col = 0; col < cols; ++col ) {
      for ( Eigen::Index row = 0; row < rows; ++row ) {
        float value = source( row, col );
        if ( IsUnknownValue( value ) )
          continue;
        target( row, col ) = value;
      }
    }
    break;
  case IntegratorMode::UpperBound:
    for ( Eigen::Index col = 0; col < cols; ++col ) {
      for ( Eigen::Index row = 0; row < rows; ++row ) {
        float value = source( row, col );
        float &target_value = target( row, col );
        if ( IsUnknownValue( value ) || IsUnknownValue( target_value ) || target_value <= value )
          continue;
        target_value = value;
      }
    }
    break;
  case IntegratorMode::LowerBound:
    for ( Eigen::Index col = 0; col < cols; ++col ) {
      for ( Eigen::Index row = 0; row < rows; ++row ) {
        float value = source( row, col );
        float &target_value = target( row, col );
        if ( IsUnknownValue( value ) || IsUnknownValue( target_value ) || target_value >= value )
          continue;
        target_value = value;
      }
    }
    break;
  default:
    throw std::invalid_argument( "Unknown integrator mode!" );
  }
}
} // namespace integrators
} // namespace map_bag
