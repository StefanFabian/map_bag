//
// Created by stefan on 07.08.24.
//

#include "map_bag/_internal/map_writer.hpp"
#include "map_bag/layers/derived_layer.hpp"
#include <algorithm>
#include <iostream>

namespace map_bag
{

MapWriter::MapWriter( Map::SharedPtr map ) : map_( std::move( map ) )
{
  update_information_.map = map_;
  update_information_.new_rows = update_information_.old_rows = map_->rows();
  update_information_.new_cols = update_information_.old_cols = map_->cols();
  update_information_.row_offset = update_information_.column_offset = 0;
}

void MapWriter::setReadOnly( bool value )
{
  read_only_ = value;
  for ( const auto &writer : layer_writers_ ) writer->setReadOnly( value );
  for ( const auto &writer : data_layer_writers_ ) writer->setReadOnly( value );
}

void MapWriter::ensureWritable() const
{
  if ( read_only_ )
    throw std::logic_error(
        "Map " + map_->id() +
        " layer data is frozen by a merge; the merge must be the final data "
        "modification to this map before commit. Map metadata stays editable." );
}

MapWriter::~MapWriter()
{
  if ( timestamp_.time_since_epoch().count() == 0 ) {
    timestamp_ = map_bag::clock::now();
  }
  map_->timestamp_ = timestamp_;
  // Fire the per-layer notifications applyChanges deferred, then the map-level one. This runs from
  // MapBagWriter's destructor after the data mutex is released, so subscribers may re-lock the map.
  map_->_notifyLayerUpdateListeners( update_information_ );
  map_->notifyUpdateListeners( update_information_ );
}

bool MapWriter::hasWritableLayer( const std::string &name ) const
{
  const auto &layer = map_->getLayer( name );
  return layer != nullptr && layer->isWritable();
}

std::vector<std::string> MapWriter::getWritableLayerNames() const
{
  std::vector<std::string> result;
  result.reserve( map_->layers_.size() );
  for ( const auto &[name, layer] : map_->layers_ ) {
    if ( !layer->isWritable() )
      continue;
    result.push_back( name );
  }
  return result;
}

MapLayerWriter &MapWriter::getLayer( const std::string &name )
{
  for ( const auto &writer : layer_writers_ ) {
    if ( writer->layer()->name() == name )
      return *writer;
  }
  const auto &layer = map_->getLayerAs<WritableMapLayer>( name );
  if ( layer == nullptr )
    throw std::invalid_argument( "Layer " + name + " does not exist or is not writable." );
  auto writer = MapLayerWriter::UniquePtr( new MapLayerWriter( layer ) );
  auto *writer_ptr = writer.get();
  writer->setReadOnly( read_only_ );
  layer_writers_.push_back( std::move( writer ) );
  return *writer_ptr;
}

const MapLayerWriter &MapWriter::getLayer( const std::string &name ) const
{
  return const_cast<MapWriter *>( this )->getLayer( name );
}

bool MapWriter::getIndexAt( const hector_math::Vector2<double> &location, MapIndex &index ) const
{
  math::coordinateToIndex( origin2D(), rows(), cols(), location, index.row, index.col,
                           map_->resolution() );
  return 0 <= index.row && 0 <= index.col && index.row < rows() && index.col < cols();
}

bool MapWriter::getIndexAt( const hector_math::Vector2<double> &location, MapRealIndex &index ) const
{
  math::coordinateToIndex( origin2D(), rows(), cols(), location, index.row, index.col,
                           map_->resolution() );
  return 0 <= index.row && 0 <= index.col && index.row < rows() && index.col < cols();
}

hector_math::Vector2d MapWriter::get2DLocationForIndex( const MapIndex &index ) const
{
  return math::indexToCoordinate( origin2D(), rows(), cols(), index.row, index.col,
                                  map_->resolution() );
}

hector_math::Vector2d MapWriter::origin2D() const
{
  return map_->info_backbuffer_.origin.topRows<2>();
}

hector_math::Vector3d MapWriter::origin() const { return map_->info_backbuffer_.origin; }

void MapWriter::setOrigin( const hector_math::Vector3d &origin )
{
  hector_math::Vector3d snapped_origin = origin;
  snapped_origin.topRows<2>() = math::snapBlockOriginToCellGrid( snapped_origin.topRows<2>(), rows(),
                                                                 cols(), map_->resolution() );
  map_->info_backbuffer_.origin = snapped_origin;
}

Eigen::Vector2d MapWriter::size() const
{
  return { static_cast<double>( rows() ) * map_->resolution(),
           static_cast<double>( cols() ) * map_->resolution() };
}

Eigen::Index MapWriter::rows() const { return map_->elevation_->back_buffer_.rows(); }

Eigen::Index MapWriter::cols() const { return map_->elevation_->back_buffer_.cols(); }

void MapWriter::resizeToContain( const hector_math::Vector2d &location )
{
  MapIndex index;
  getIndexAt( location, index );
  resizeToFit( index.row, index.col, 1, 1 );
}

void MapWriter::resizeToContain( const hector_math::Vector2d &a, const hector_math::Vector2d &b )
{

  MapIndex min;
  MapIndex max;
  getIndexAt( a, min );
  getIndexAt( b, max );
  if ( min.row > max.row )
    std::swap( min.row, max.row );
  if ( min.col > max.col )
    std::swap( min.col, max.col );

  resizeToFit( min.row, min.col, max.row - min.row + 1, max.col - min.col + 1 );
}

void MapWriter::resizeToFit( Eigen::Index &first_row, Eigen::Index &first_col, Eigen::Index rows,
                             Eigen::Index cols )
{
  ensureWritable();
  const Eigen::Index current_rows = this->rows();
  const Eigen::Index current_cols = this->cols();
  Eigen::Index last_row = first_row + rows - 1;
  Eigen::Index last_col = first_col + cols - 1;
  if ( 0 <= first_row && last_row < current_rows && 0 <= first_col && last_col < current_cols )
    return; // No resize necessary
  Eigen::Index new_rows = current_rows;
  Eigen::Index new_cols = current_cols;

  // Has to be resized
  Eigen::Index x0_offset = 0;
  if ( first_row < 0 ) {
    new_rows += -first_row;
    x0_offset = -first_row;
  }
  if ( last_row >= current_rows ) {
    Eigen::Index grow = last_row - current_rows + 1;
    new_rows += grow;
  }

  Eigen::Index y0_offset = 0;
  if ( first_col < 0 ) {
    new_cols += -first_col;
    y0_offset = -first_col;
  }
  if ( last_col >= current_cols ) {
    Eigen::Index grow = last_col - current_cols + 1;
    new_cols += grow;
  }

  assert( x0_offset >= 0 && y0_offset >= 0 );
  // Align to max resolution factor so lower-resolution layers get clean integer-aligned resizes
  const int max_rf = map_->maxResolutionFactor();
  if ( max_rf > 1 ) {
    // Round offset up to next multiple of max_rf
    Eigen::Index x0_remainder = x0_offset % max_rf;
    if ( x0_remainder != 0 ) {
      Eigen::Index pad = max_rf - x0_remainder;
      x0_offset += pad;
      new_rows += pad;
    }
    Eigen::Index y0_remainder = y0_offset % max_rf;
    if ( y0_remainder != 0 ) {
      Eigen::Index pad = max_rf - y0_remainder;
      y0_offset += pad;
      new_cols += pad;
    }
    // Round new dimensions up to next multiple of max_rf
    Eigen::Index row_remainder = new_rows % max_rf;
    if ( row_remainder != 0 )
      new_rows += max_rf - row_remainder;
    Eigen::Index col_remainder = new_cols % max_rf;
    if ( col_remainder != 0 )
      new_cols += max_rf - col_remainder;
  }

  map_->resizeMap( new_rows, new_cols, x0_offset, y0_offset );
  // Keep transition source blocks in sync with the shifted index space
  for ( auto &t : map_->transitions_backbuffer_ ) {
    t.source_block.x0 += x0_offset;
    t.source_block.y0 += y0_offset;
  }
  first_row += x0_offset;
  first_col += y0_offset;
  update_information_.new_rows = new_rows;
  update_information_.new_cols = new_cols;
  update_information_.row_offset += x0_offset;
  update_information_.column_offset += y0_offset;
}

void MapWriter::applyChanges()
{
  update_information_.layer_updates.reserve( layer_writers_.size() + data_layer_writers_.size() );
  for ( const auto &writer : layer_writers_ ) {
    update_information_.layer_updates.push_back( { writer->layer(), writer->updatedBlock() } );
  }
  for ( const auto &writer : data_layer_writers_ ) {
    update_information_.layer_updates.push_back( { writer->layer(), writer->updatedBlock() } );
  }
  map_->_finishUpdate( update_information_ );
}

double MapWriter::gradientX() const { return map_->info_backbuffer_.gradient_x; }

void MapWriter::setGradientX( double value ) { map_->info_backbuffer_.gradient_x = value; }

double MapWriter::gradientY() const { return map_->info_backbuffer_.gradient_y; }

void MapWriter::setGradientY( double value ) { map_->info_backbuffer_.gradient_y = value; }

void MapWriter::setTimestamp( map_bag::clock::time_point timestamp ) { timestamp_ = timestamp; }

void MapWriter::updateDerivedLayerParameters( const std::string &name,
                                              const DerivedLayerParameters &parameters )
{
  auto layer = map_->getLayerAs<DerivedMapLayer>( name );
  if ( layer == nullptr )
    throw std::invalid_argument( "Layer " + name + " does not exist or is not derived." );
  hector_math::BlockIndices updated_block = layer->updateParameters( parameters );
  auto it = std::find_if( update_information_.layer_updates.begin(),
                          update_information_.layer_updates.end(),
                          [&]( const auto &item ) { return item.layer == layer; } );
  if ( it == update_information_.layer_updates.end() ) {
    update_information_.layer_updates.push_back( { layer, updated_block } );
  } else {
    it->updated_block.includeInPlace( updated_block );
  }
}

void MapWriter::addTransition( const MapTransition &transition )
{
  map_->transitions_backbuffer_.push_back( transition );
}

void MapWriter::addTransition( MapTransition &&transition )
{
  map_->transitions_backbuffer_.push_back( std::move( transition ) );
}

size_t MapWriter::removeTransition( const MapTransition &transition )
{
  auto &transitions = map_->transitions_backbuffer_;
  auto it = std::remove( transitions.begin(), transitions.end(), transition );
  size_t count = std::distance( it, transitions.end() );
  transitions.erase( it, transitions.end() );
  return count;
}

size_t MapWriter::removeTransitionsTo( const map_id_t &target_map_id )
{
  auto &transitions = map_->transitions_backbuffer_;
  auto it = std::remove_if( transitions.begin(), transitions.end(),
                            [&]( const auto &t ) { return t.target_map_id == target_map_id; } );
  size_t count = std::distance( it, transitions.end() );
  transitions.erase( it, transitions.end() );
  return count;
}

void MapWriter::clearTransitions() { map_->transitions_backbuffer_.clear(); }

const std::vector<MapTransition> &MapWriter::transitions() const
{
  return map_->transitions_backbuffer_;
}

} // namespace map_bag
