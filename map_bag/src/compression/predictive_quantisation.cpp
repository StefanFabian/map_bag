//
// Created by Stefan Fabian on 19.02.26.
//

#include "predictive_quantisation.hpp"
#include "map_bag/_internal/defs.hpp"
#include "zstd_helpers.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace map_bag::compression
{

namespace
{

// ── Stage 1 - Validity Mask (RLE) ───────────────────

void encodeVarint( uint32_t value, std::vector<uint8_t> &out )
{
  do {
    uint8_t byte = value & 0x7F;
    value >>= 7;
    if ( value != 0 )
      byte |= 0x80;
    out.push_back( byte );
  } while ( value != 0 );
}

uint32_t decodeVarint( const std::vector<uint8_t> &buf, size_t &pos )
{
  uint32_t result = 0;
  uint32_t shift = 0;
  while ( pos < buf.size() ) {
    uint8_t byte = buf[pos++];
    result |= static_cast<uint32_t>( byte & 0x7F ) << shift;
    if ( ( byte & 0x80 ) == 0 )
      return result;
    shift += 7;
  }
  throw std::runtime_error( "Truncated varint in validity mask" );
}

std::vector<uint8_t> encodeValidityMask( Eigen::Ref<const hector_math::GridMapf> grid )
{
  const Eigen::Index rows = grid.rows();
  const Eigen::Index cols = grid.cols();
  std::vector<uint8_t> result;
  if ( rows == 0 || cols == 0 )
    return result;

  bool current_known = IsKnownValue( grid( 0, 0 ) );
  result.push_back( current_known ? 1 : 0 );
  uint32_t run_length = 0;

  for ( Eigen::Index c = 0; c < cols; ++c ) {
    for ( Eigen::Index r = 0; r < rows; ++r ) {
      bool known = IsKnownValue( grid( r, c ) );
      if ( known == current_known ) {
        ++run_length;
      } else {
        encodeVarint( run_length, result );
        current_known = known;
        run_length = 1;
      }
    }
  }
  encodeVarint( run_length, result );
  return result;
}

std::vector<uint8_t> decodeValidityMask( const std::vector<uint8_t> &encoded, int32_t rows,
                                         int32_t cols )
{
  const size_t total = static_cast<size_t>( rows ) * cols;
  std::vector<uint8_t> mask( total, 0 );
  if ( encoded.empty() || total == 0 )
    return mask;

  uint8_t current_known = encoded[0] != 0 ? 1 : 0;
  size_t pos = 1;
  size_t idx = 0;

  while ( pos < encoded.size() && idx < total ) {
    uint32_t run = decodeVarint( encoded, pos );
    size_t end = std::min( idx + run, total );
    if ( current_known ) {
      for ( size_t i = idx; i < end; ++i ) mask[i] = 1;
    }
    idx = end;
    current_known = current_known ? 0 : 1;
  }
  return mask;
}

// ── Stage 3 - Quantisation ──────────────────────────

inline int32_t quantise( float value, float accuracy )
{
  return static_cast<int32_t>(
      std::lround( static_cast<double>( value ) / static_cast<double>( accuracy ) ) );
}

inline float dequantise( int32_t level, float accuracy )
{
  return static_cast<float>( static_cast<double>( level ) * static_cast<double>( accuracy ) );
}

// ── Stage 4 - MED Prediction ────────────────────────

inline int32_t medPredict( int32_t a, int32_t b, int32_t c )
{
  if ( c >= std::max( a, b ) )
    return std::min( a, b );
  if ( c <= std::min( a, b ) )
    return std::max( a, b );
  return a + b - c;
}

std::vector<int32_t> applyPrediction( const std::vector<int32_t> &quantised,
                                      const std::vector<uint8_t> &mask, int32_t rows, int32_t cols )
{
  std::vector<int32_t> residuals( quantised.size() );
  for ( int32_t c = 0; c < cols; ++c ) {
    for ( int32_t r = 0; r < rows; ++r ) {
      const size_t idx = static_cast<size_t>( c ) * rows + r;
      if ( !mask[idx] ) {
        residuals[idx] = 0;
        continue;
      }
      int32_t q = quantised[idx];
      int32_t predicted;

      // We process column by column. The "previous" cells in our 1D layout:
      // - Above: r-1  (idx - 1)
      // - Left:  c-1  (idx - rows)
      // - Top-Left:   (idx - rows - 1)

      if ( r == 0 && c == 0 ) {
        predicted = 0;
      } else if ( r == 0 ) {
        predicted = quantised[idx - rows]; // Left
      } else if ( c == 0 ) {
        predicted = quantised[idx - 1]; // Above
      } else {
        predicted =
            medPredict( quantised[idx - 1], quantised[idx - rows], quantised[idx - rows - 1] );
      }
      residuals[idx] = q - predicted;
    }
  }
  return residuals;
}

std::vector<int32_t> undoPrediction( const std::vector<int32_t> &residuals,
                                     const std::vector<uint8_t> &mask, int32_t rows, int32_t cols )
{
  std::vector<int32_t> quantised( residuals.size() );
  for ( int32_t c = 0; c < cols; ++c ) {
    for ( int32_t r = 0; r < rows; ++r ) {
      const size_t idx = static_cast<size_t>( c ) * rows + r;
      if ( !mask[idx] ) {
        quantised[idx] = 0;
        continue;
      }
      int32_t predicted;

      // We process column by column. The "previous" cells in our 1D layout:
      // - Above: r-1  (idx - 1)
      // - Left:  c-1  (idx - rows)
      // - Top-Left:   (idx - rows - 1)

      if ( r == 0 && c == 0 ) {
        predicted = 0;
      } else if ( r == 0 ) {
        predicted = quantised[idx - rows]; // Left
      } else if ( c == 0 ) {
        predicted = quantised[idx - 1]; // Above
      } else {
        predicted =
            medPredict( quantised[idx - 1], quantised[idx - rows], quantised[idx - rows - 1] );
      }
      quantised[idx] = residuals[idx] + predicted;
    }
  }
  return quantised;
}

// ── Stage 5 - Zigzag + Entropy Coding ───────────────

inline uint32_t zigzagEncode( int32_t n )
{
  return static_cast<uint32_t>( ( n << 1 ) ^ ( n >> 31 ) );
}

inline int32_t zigzagDecode( uint32_t n )
{
  uint32_t mask = ( n & 1U ) ? ~0U : 0U;
  return static_cast<int32_t>( ( n >> 1 ) ^ mask );
}

std::vector<uint8_t> entropyEncode( const std::vector<int32_t> &residuals )
{
  std::vector<uint8_t> raw( residuals.size() * sizeof( uint32_t ) );
  for ( size_t i = 0; i < residuals.size(); ++i ) {
    uint32_t z = zigzagEncode( residuals[i] );
    size_t offset = i * sizeof( uint32_t );
    raw[offset + 0] = static_cast<uint8_t>( z );
    raw[offset + 1] = static_cast<uint8_t>( z >> 8 );
    raw[offset + 2] = static_cast<uint8_t>( z >> 16 );
    raw[offset + 3] = static_cast<uint8_t>( z >> 24 );
  }
  return zstdCompress( raw.data(), raw.size() );
}

std::vector<int32_t> entropyDecode( const std::vector<uint8_t> &compressed, size_t num_cells )
{
  size_t raw_size = num_cells * sizeof( uint32_t );
  std::vector<uint8_t> raw = zstdDecompress( compressed.data(), compressed.size(), raw_size );

  std::vector<int32_t> residuals( num_cells );
  for ( size_t i = 0; i < num_cells; ++i ) {
    size_t offset = i * sizeof( uint32_t );
    uint32_t z = static_cast<uint32_t>( raw[offset] ) |
                 ( static_cast<uint32_t>( raw[offset + 1] ) << 8 ) |
                 ( static_cast<uint32_t>( raw[offset + 2] ) << 16 ) |
                 ( static_cast<uint32_t>( raw[offset + 3] ) << 24 );
    residuals[i] = zigzagDecode( z );
  }
  return residuals;
}

} // namespace

CompressedLayer compressPredictiveQuantisation( Eigen::Ref<const hector_math::GridMapf> grid,
                                                const CompressionConfig &config )
{
  CompressedLayer result;
  result.rows = static_cast<int32_t>( grid.rows() );
  result.cols = static_cast<int32_t>( grid.cols() );
  result.accuracy = config.accuracy;
  result.method = CompressionMethod::PredictiveQuantisation;

  if ( result.rows == 0 || result.cols == 0 )
    return result;

  const size_t total = static_cast<size_t>( result.rows ) * result.cols;

  // Stage 1: Extract validity mask
  result.validity_mask = encodeValidityMask( grid );
  std::vector<uint8_t> mask = decodeValidityMask( result.validity_mask, result.rows, result.cols );

  // Stage 2: Find offset (minimum known value)
  float min_val = std::numeric_limits<float>::max();
  for ( Eigen::Index c = 0; c < grid.cols(); ++c ) {
    for ( Eigen::Index r = 0; r < grid.rows(); ++r ) {
      float v = grid( r, c );
      if ( IsKnownValue( v ) && v < min_val )
        min_val = v;
    }
  }
  result.value_offset = ( min_val == std::numeric_limits<float>::max() ) ? 0.0f : min_val;

  // Stage 3: Quantise (with offset subtraction in double to avoid cancellation error).
  // After computing q, verify that the float round-trip stays within ε/2.
  // If float casting pushes the result beyond the bound, adjust q by ±1.
  const double offset_d = static_cast<double>( result.value_offset );
  const double accuracy_d = static_cast<double>( config.accuracy );
  const float half_accuracy = config.accuracy / 2.0f;
  std::vector<int32_t> quantised( total, 0 );
  for ( Eigen::Index c = 0; c < grid.cols(); ++c ) {
    for ( Eigen::Index r = 0; r < grid.rows(); ++r ) {
      size_t idx = static_cast<size_t>( c ) * result.rows + r;
      if ( mask[idx] ) {
        float v = grid( r, c );
        double shifted = static_cast<double>( v ) - offset_d;
        int32_t q = static_cast<int32_t>( std::lround( shifted / accuracy_d ) );
        // Pick the integer q whose float reconstruction is closest to v.
        // Due to float spacing, the gap between adjacent quantum-level floats can
        // slightly exceed accuracy, so the midpoint error may exceed ε/2 by up to 1 ULP.
        float recon = static_cast<float>( static_cast<double>( q ) * accuracy_d + offset_d );
        float best_err = std::abs( v - recon );
        for ( int32_t dq : { -1, 1 } ) {
          float r2 = static_cast<float>( static_cast<double>( q + dq ) * accuracy_d + offset_d );
          float e2 = std::abs( v - r2 );
          if ( e2 < best_err ) {
            best_err = e2;
            q = q + dq;
          }
        }
        quantised[idx] = q;
      }
    }
  }

  // Stage 4: MED prediction
  std::vector<int32_t> residuals = applyPrediction( quantised, mask, result.rows, result.cols );

  // Stage 5: Entropy coding
  result.data = entropyEncode( residuals );
  return result;
}

hector_math::GridMapf decompressPredictiveQuantisation( const CompressedLayer &compressed )
{
  hector_math::GridMapf grid( compressed.rows, compressed.cols );
  if ( compressed.rows == 0 || compressed.cols == 0 )
    return grid;

  const size_t total = static_cast<size_t>( compressed.rows ) * compressed.cols;

  // Stage 1: Decode validity mask
  std::vector<uint8_t> mask =
      decodeValidityMask( compressed.validity_mask, compressed.rows, compressed.cols );

  // Stage 5 (inverse): Entropy decode
  std::vector<int32_t> residuals = entropyDecode( compressed.data, total );

  // Stage 4 (inverse): Undo MED prediction
  std::vector<int32_t> quantised =
      undoPrediction( residuals, mask, compressed.rows, compressed.cols );

  // Stages 3+2 (inverse): Dequantise and add offset (in double to match encoder precision)
  const double offset_d = static_cast<double>( compressed.value_offset );
  const double accuracy_d = static_cast<double>( compressed.accuracy );
  for ( Eigen::Index c = 0; c < compressed.cols; ++c ) {
    for ( Eigen::Index r = 0; r < compressed.rows; ++r ) {
      size_t idx = static_cast<size_t>( c ) * compressed.rows + r;
      if ( mask[idx] ) {
        grid( r, c ) =
            static_cast<float>( static_cast<double>( quantised[idx] ) * accuracy_d + offset_d );
      } else {
        grid( r, c ) = UnknownValue;
      }
    }
  }
  return grid;
}

} // namespace map_bag::compression
