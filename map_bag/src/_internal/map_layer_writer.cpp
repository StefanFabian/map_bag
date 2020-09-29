//
// Created by stefan on 01.08.24.
//

#include "map_bag/_internal/map_layer_writer.hpp"

#include <stdexcept>

namespace map_bag
{

MapLayerWriter::MapLayerWriter( WritableMapLayer::SharedPtr layer ) : layer_( std::move( layer ) )
{
}

MapLayerWriter::~MapLayerWriter() = default;

void MapLayerWriter::ensureWritable() const
{
  if ( read_only_ )
    throw std::logic_error( "Layer " + layer_->name() +
                            " is frozen by a merge; the merge must be the final data modification "
                            "to this map before commit." );
}

float &MapLayerWriter::operator()( const MapIndex &index )
{
  return ( *this )( index.row, index.col );
}

const float &MapLayerWriter::operator()( const MapIndex &index ) const
{
  return ( *this )( index.row, index.col );
}

float &MapLayerWriter::operator()( Eigen::Index row, Eigen::Index col )
{
  ensureWritable();
  assert( 0 <= row && row < rows() && 0 <= col && col < cols() );
  block_.includeInPlace( row, col );
  return layer_->backbuffer()( row, col );
}

const float &MapLayerWriter::operator()( Eigen::Index row, Eigen::Index col ) const
{
  return layer_->backbuffer()( row, col );
}

Eigen::Block<hector_math::GridMapf, 1, Eigen::Dynamic> MapLayerWriter::row( Eigen::Index row )
{
  ensureWritable();
  assert( 0 <= row && row < rows() );
  block_.includeInPlace( { row, 0, 1, cols() } );
  return layer_->backbuffer().row( row );
}

Eigen::Block<const hector_math::GridMapf, 1, Eigen::Dynamic> MapLayerWriter::row( Eigen::Index row ) const
{
  // No clue why this const cast to make it const is necessary, but it is
  return const_cast<const hector_math::GridMapf &>( layer_->backbuffer() ).row( row );
}

Eigen::Block<hector_math::GridMapf, Eigen::Dynamic, 1, true> MapLayerWriter::col( Eigen::Index col )
{
  ensureWritable();
  assert( 0 <= col && col < cols() );
  block_.includeInPlace( { 0, col, rows(), 1 } );
  return layer_->backbuffer().col( col );
}

Eigen::Block<const hector_math::GridMapf, Eigen::Dynamic, 1, true>
MapLayerWriter::col( Eigen::Index col ) const
{
  // No clue why this const cast to make it const is necessary, but it is
  return const_cast<const hector_math::GridMapf &>( layer_->backbuffer() ).col( col );
}

Eigen::Block<hector_math::GridMapf> MapLayerWriter::block( Eigen::Index x, Eigen::Index y,
                                                           Eigen::Index rows, Eigen::Index cols )
{
  ensureWritable();
  assert( 0 <= x && x + rows <= this->rows() && 0 <= y && y + cols <= this->cols() );
  block_.includeInPlace( { x, y, rows, cols } );
  return layer_->backbuffer().block( x, y, rows, cols );
}

Eigen::Block<const hector_math::GridMapf>
MapLayerWriter::block( Eigen::Index x, Eigen::Index y, Eigen::Index rows, Eigen::Index cols ) const
{
  // No clue why this const cast to make it const is necessary, but it is
  return const_cast<const hector_math::GridMapf &>( layer_->backbuffer() ).block( x, y, rows, cols );
}

hector_math::GridMapf &MapLayerWriter::map()
{
  ensureWritable();
  block_ = { 0, 0, rows(), cols() };
  return layer_->backbuffer();
}

const hector_math::GridMapf &MapLayerWriter::map() const { return layer_->backbuffer(); }

const WritableMapLayer::SharedPtr &MapLayerWriter::layer() { return layer_; }

Eigen::Index MapLayerWriter::rows() { return layer_->backbuffer().rows(); }

Eigen::Index MapLayerWriter::cols() { return layer_->backbuffer().cols(); }
} // namespace map_bag
