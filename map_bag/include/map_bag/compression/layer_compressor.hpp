//
// Created by Stefan Fabian on 19.02.26.
//

#ifndef MAP_BAG_COMPRESSION_LAYER_COMPRESSOR_HPP
#define MAP_BAG_COMPRESSION_LAYER_COMPRESSOR_HPP

#include <cstdint>
#include <vector>

#include <hector_math/types/eigen.h>

namespace map_bag::compression
{

/// Compression method identifier.
enum class CompressionMethod : uint8_t {
  /// Raw zstd: quantise to accuracy, then zstd-compress the rounded float array.
  /// Simple baseline with no spatial prediction.
  RawZstd = 0,

  /// Predictive quantisation: NaN mask extraction, offset subtraction, uniform scalar
  /// quantisation, Median Edge Detector (MED) spatial prediction, zigzag encoding,
  /// and zstd entropy coding. Exploits spatial correlation for superior compression.
  PredictiveQuantisation = 1,
};

/// Configuration for layer compression.
/// The accuracy parameter bounds the reconstruction error of known cells.
struct CompressionConfig {
  CompressionConfig( CompressionMethod method = CompressionMethod::PredictiveQuantisation,
                     float accuracy = 0.001f )
      : method( method ), accuracy( accuracy )
  {
  }

  /// Accuracy in the unit of the layer. Must be positive.
  /// The maximum reconstruction error is accuracy/2 plus float rounding of up to 1 ULP of the value.
  float accuracy = 0.001f;

  /// Compression method to use.
  CompressionMethod method = CompressionMethod::PredictiveQuantisation;
};

/// Result of compressing a float grid layer.
struct CompressedLayer {
  int32_t rows = 0;
  int32_t cols = 0;
  float accuracy = 0;
  /// Value subtracted before quantisation (minimum known value). Only for PredictiveQuantisation.
  float value_offset = 0;
  /// Compression method used.
  CompressionMethod method = CompressionMethod::PredictiveQuantisation;

  /// RLE-encoded validity mask (1 = known, 0 = unknown/NaN). Only for PredictiveQuantisation.
  std::vector<uint8_t> validity_mask;

  /// Compressed data payload.
  std::vector<uint8_t> data;

  /// Total compressed size in bytes (mask + data + metadata).
  size_t compressedSize() const;

  /// Uncompressed size in bytes (rows * cols * sizeof(float)).
  size_t uncompressedSize() const;
};

/// Compress a float grid. Unknown (NaN) cells are preserved exactly.
/// @param grid  Input float grid (may contain NaN for unknown cells).
/// @param config  Compression parameters.
/// @return Compressed representation.
CompressedLayer compress( Eigen::Ref<const hector_math::GridMapf> grid,
                          const CompressionConfig &config );

/// Decompress a CompressedLayer back to a float grid.
/// Unknown cells are restored as map_bag::UnknownValue.
/// @param compressed  Previously compressed layer data.
/// @return Reconstructed float grid.
hector_math::GridMapf decompress( const CompressedLayer &compressed );

} // namespace map_bag::compression

#endif // MAP_BAG_COMPRESSION_LAYER_COMPRESSOR_HPP
