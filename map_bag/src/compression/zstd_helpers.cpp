//
// Created by Stefan Fabian on 19.02.26.
//

#include "zstd_helpers.hpp"

#include <stdexcept>
#include <string>
#include <zstd.h>

namespace map_bag::compression
{

std::vector<uint8_t> zstdCompress( const uint8_t *src, size_t src_size )
{
  size_t bound = ZSTD_compressBound( src_size );
  std::vector<uint8_t> out( bound );
  size_t compressed_size = ZSTD_compress( out.data(), bound, src, src_size, 3 );
  if ( ZSTD_isError( compressed_size ) ) {
    throw std::runtime_error( std::string( "zstd compression failed: " ) +
                              ZSTD_getErrorName( compressed_size ) );
  }
  out.resize( compressed_size );
  return out;
}

std::vector<uint8_t> zstdDecompress( const uint8_t *src, size_t src_size, size_t dst_size )
{
  std::vector<uint8_t> out( dst_size );
  size_t decompressed_size = ZSTD_decompress( out.data(), dst_size, src, src_size );
  if ( ZSTD_isError( decompressed_size ) ) {
    throw std::runtime_error( std::string( "zstd decompression failed: " ) +
                              ZSTD_getErrorName( decompressed_size ) );
  }
  if ( decompressed_size != dst_size ) {
    throw std::runtime_error(
        "zstd decompression failed: decompressed size does not match expected size" );
  }
  return out;
}

} // namespace map_bag::compression
