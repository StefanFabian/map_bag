//
// Created by Stefan Fabian on 19.02.26.
//

#include "raw_zstd.hpp"
#include "map_bag/_internal/defs.hpp"
#include "zstd_helpers.hpp"

#include <cmath>
#include <vector>

namespace map_bag::compression
{

CompressedLayer compressRawZstd( Eigen::Ref<const hector_math::GridMapf> grid,
                                 const CompressionConfig &config )
{
  CompressedLayer result;
  result.rows = static_cast<int32_t>( grid.rows() );
  result.cols = static_cast<int32_t>( grid.cols() );
  result.accuracy = config.accuracy;
  result.method = CompressionMethod::RawZstd;

  if ( result.rows == 0 || result.cols == 0 )
    return result;

  const size_t total = static_cast<size_t>( result.rows ) * result.cols;

  // Quantise to a float buffer (round to nearest multiple of accuracy).
  const double accuracy = config.accuracy;
  std::vector<float> quantised( total );
  for ( Eigen::Index c = 0; c < grid.cols(); ++c ) {
    for ( Eigen::Index r = 0; r < grid.rows(); ++r ) {
      size_t idx = static_cast<size_t>( c ) * result.rows + r; // Column-major order
      const float v = grid( r, c );
      if ( IsKnownValue( v ) ) {
        double dv = static_cast<double>( v );
        float recon = static_cast<float>( std::round( dv / accuracy ) * accuracy );
        quantised[idx] = recon;
      } else {
        quantised[idx] = v; // Preserve NaN
      }
    }
  }

  // zstd compress the float array
  const auto *bytes = reinterpret_cast<const uint8_t *>( quantised.data() );
  result.data = zstdCompress( bytes, total * sizeof( float ) );
  return result;
}

hector_math::GridMapf decompressRawZstd( const CompressedLayer &compressed )
{
  if ( compressed.rows == 0 || compressed.cols == 0 )
    return { compressed.rows, compressed.cols };

  const size_t total = static_cast<size_t>( compressed.rows ) * compressed.cols;
  std::vector<uint8_t> raw =
      zstdDecompress( compressed.data.data(), compressed.data.size(), total * sizeof( float ) );
  const auto *floats = reinterpret_cast<const float *>( raw.data() );
  return Eigen::Map<const Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor>>(
             floats, compressed.rows, compressed.cols )
      .eval();
}

} // namespace map_bag::compression
