//
// Created by Stefan Fabian on 19.02.26.
//

#ifndef MAP_BAG_COMPRESSION_ZSTD_HELPERS_HPP
#define MAP_BAG_COMPRESSION_ZSTD_HELPERS_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

namespace map_bag::compression
{

std::vector<uint8_t> zstdCompress( const uint8_t *src, size_t src_size );
std::vector<uint8_t> zstdDecompress( const uint8_t *src, size_t src_size, size_t dst_size );

} // namespace map_bag::compression

#endif // MAP_BAG_COMPRESSION_ZSTD_HELPERS_HPP
