//
// Created by Stefan Fabian on 19.02.26.
//

#include "map_bag/compression/layer_compressor.hpp"
#include "./predictive_quantisation.hpp"
#include "./raw_zstd.hpp"

#include <stdexcept>

namespace map_bag::compression
{

size_t CompressedLayer::compressedSize() const
{
  return validity_mask.size() + data.size() + sizeof( rows ) + sizeof( cols ) + sizeof( accuracy ) +
         sizeof( value_offset ) + sizeof( method );
}

size_t CompressedLayer::uncompressedSize() const
{
  return static_cast<size_t>( rows ) * cols * sizeof( float );
}

CompressedLayer compress( Eigen::Ref<const hector_math::GridMapf> grid,
                          const CompressionConfig &config )
{
  if ( config.accuracy <= 0 ) {
    throw std::invalid_argument( "Accuracy must be positive" );
  }

  switch ( config.method ) {
  case CompressionMethod::RawZstd:
    return compressRawZstd( grid, config );
  case CompressionMethod::PredictiveQuantisation:
    return compressPredictiveQuantisation( grid, config );
  default:
    throw std::invalid_argument( "Unknown compression method" );
  }
}

hector_math::GridMapf decompress( const CompressedLayer &compressed )
{
  if ( compressed.rows < 0 || compressed.cols < 0 ) {
    throw std::invalid_argument( "Invalid compressed layer dimensions" );
  }
  switch ( compressed.method ) {
  case CompressionMethod::RawZstd:
    return decompressRawZstd( compressed );
  case CompressionMethod::PredictiveQuantisation:
    return decompressPredictiveQuantisation( compressed );
  default:
    throw std::invalid_argument( "Unknown compression method" );
  }
}

} // namespace map_bag::compression
