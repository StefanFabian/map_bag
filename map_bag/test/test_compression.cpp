//
// Created by Stefan Fabian on 19.02.26.
//

#include "map_bag/_internal/defs.hpp"
#include "map_bag/compression/layer_compressor.hpp"

#include <gtest/gtest.h>
#include <random>

using namespace map_bag;
using namespace map_bag::compression;
using namespace hector_math;

namespace
{

GridMapf generateSmoothTerrain( Eigen::Index rows, Eigen::Index cols, unsigned seed = 42 )
{
  std::mt19937 gen( seed );
  std::normal_distribution<float> noise( 0.0f, 0.02f );
  GridMapf grid( rows, cols );
  for ( Eigen::Index r = 0; r < rows; ++r ) {
    for ( Eigen::Index c = 0; c < cols; ++c ) {
      grid( r, c ) = 5.0f + 0.01f * r + 0.005f * c + noise( gen );
    }
  }
  return grid;
}

GridMapf generateWithNanBorder( Eigen::Index rows, Eigen::Index cols, unsigned seed = 42 )
{
  GridMapf grid = generateSmoothTerrain( rows, cols, seed );
  for ( Eigen::Index r = 0; r < rows; ++r ) {
    for ( Eigen::Index c = 0; c < cols; ++c ) {
      if ( r == 0 || r == rows - 1 || c == 0 || c == cols - 1 ) {
        grid( r, c ) = UnknownValue;
      }
    }
  }
  return grid;
}

void verifyAccuracy( const GridMapf &original, const GridMapf &reconstructed, float accuracy )
{
  ASSERT_EQ( original.rows(), reconstructed.rows() );
  ASSERT_EQ( original.cols(), reconstructed.cols() );
  for ( Eigen::Index r = 0; r < original.rows(); ++r ) {
    for ( Eigen::Index c = 0; c < original.cols(); ++c ) {
      if ( IsKnownValue( original( r, c ) ) ) {
        ASSERT_TRUE( IsKnownValue( reconstructed( r, c ) ) )
            << "Cell (" << r << "," << c << ") should be known";
        float error = std::abs( original( r, c ) - reconstructed( r, c ) );
        // Rounding the reconstruction to float adds up to 1 ULP to the quantisation error.
        float max_error =
            accuracy / 2.0f + std::numeric_limits<float>::epsilon() * std::abs( original( r, c ) );
        ASSERT_LE( error, max_error )
            << "Cell (" << r << "," << c << "): error=" << error << " > max_error=" << max_error;
      } else {
        ASSERT_TRUE( IsUnknownValue( reconstructed( r, c ) ) )
            << "Cell (" << r << "," << c << ") should be unknown";
      }
    }
  }
}

} // namespace

// ═══════════════════════════════════════════════════════════════════════════
// PredictiveQuantisation tests
// ═══════════════════════════════════════════════════════════════════════════

TEST( PredictiveQuantisationTest, accuracyGuarantee )
{
  GridMapf grid = generateSmoothTerrain( 50, 50 );
  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
  EXPECT_LT( compressed.compressedSize(), compressed.uncompressedSize() );
}

TEST( PredictiveQuantisationTest, nanPreservation )
{
  GridMapf grid = generateWithNanBorder( 20, 20 );
  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( PredictiveQuantisationTest, allNan )
{
  GridMapf grid( 10, 10 );
  grid.setConstant( UnknownValue );

  CompressionConfig config;
  config.method = CompressionMethod::PredictiveQuantisation;
  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  ASSERT_EQ( reconstructed.rows(), 10 );
  ASSERT_EQ( reconstructed.cols(), 10 );
  for ( Eigen::Index r = 0; r < 10; ++r ) {
    for ( Eigen::Index c = 0; c < 10; ++c ) {
      EXPECT_TRUE( IsUnknownValue( reconstructed( r, c ) ) );
    }
  }
}

TEST( PredictiveQuantisationTest, allKnown )
{
  std::mt19937 gen( 42 );
  std::uniform_real_distribution<float> dist( -10.0f, 10.0f );
  GridMapf grid( 30, 30 );
  for ( Eigen::Index r = 0; r < 30; ++r ) {
    for ( Eigen::Index c = 0; c < 30; ++c ) { grid( r, c ) = dist( gen ); }
  }

  CompressionConfig config;
  config.accuracy = 0.01f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( PredictiveQuantisationTest, singleCell )
{
  GridMapf grid( 1, 1 );
  grid( 0, 0 ) = 3.14159f;

  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( PredictiveQuantisationTest, singleCellNan )
{
  GridMapf grid( 1, 1 );
  grid( 0, 0 ) = UnknownValue;

  CompressionConfig config;
  config.method = CompressionMethod::PredictiveQuantisation;
  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  EXPECT_TRUE( IsUnknownValue( reconstructed( 0, 0 ) ) );
}

TEST( PredictiveQuantisationTest, emptyGrid )
{
  GridMapf grid( 0, 0 );

  CompressionConfig config;
  config.method = CompressionMethod::PredictiveQuantisation;
  CompressedLayer compressed = compress( grid, config );
  EXPECT_EQ( compressed.rows, 0 );
  EXPECT_EQ( compressed.cols, 0 );

  GridMapf reconstructed = decompress( compressed );
  EXPECT_EQ( reconstructed.rows(), 0 );
  EXPECT_EQ( reconstructed.cols(), 0 );
}

TEST( PredictiveQuantisationTest, constantGrid )
{
  GridMapf grid( 50, 50 );
  grid.setConstant( 42.0f );

  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
  EXPECT_LT( compressed.compressedSize(), compressed.uncompressedSize() / 4 );
}

TEST( PredictiveQuantisationTest, variousAccuracies )
{
  GridMapf grid = generateSmoothTerrain( 40, 40 );
  std::vector<float> accuracies = { 0.1f, 0.01f, 0.001f, 0.0001f };

  size_t prev_size = 0;
  for ( float acc : accuracies ) {
    CompressionConfig config;
    config.accuracy = acc;
    config.method = CompressionMethod::PredictiveQuantisation;

    CompressedLayer compressed = compress( grid, config );
    GridMapf reconstructed = decompress( compressed );

    verifyAccuracy( grid, reconstructed, acc );

    if ( prev_size > 0 ) {
      EXPECT_GE( compressed.data.size(), prev_size );
    }
    prev_size = compressed.data.size();
  }
}

TEST( PredictiveQuantisationTest, largeGrid )
{
  GridMapf grid = generateSmoothTerrain( 200, 200 );
  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );

  float ratio = static_cast<float>( compressed.uncompressedSize() ) / compressed.compressedSize();
  EXPECT_GT( ratio, 3.0f );
}

TEST( PredictiveQuantisationTest, negativeValues )
{
  GridMapf grid( 10, 10 );
  for ( Eigen::Index r = 0; r < 10; ++r ) {
    for ( Eigen::Index c = 0; c < 10; ++c ) { grid( r, c ) = -5.0f + 0.1f * r; }
  }

  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( PredictiveQuantisationTest, checkerboardNan )
{
  GridMapf grid( 10, 10 );
  for ( Eigen::Index r = 0; r < 10; ++r ) {
    for ( Eigen::Index c = 0; c < 10; ++c ) {
      if ( ( r + c ) % 2 == 0 ) {
        grid( r, c ) = 1.0f + 0.01f * r;
      } else {
        grid( r, c ) = UnknownValue;
      }
    }
  }

  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( PredictiveQuantisationTest, wideRange )
{
  GridMapf grid( 20, 20 );
  for ( Eigen::Index r = 0; r < 20; ++r ) {
    for ( Eigen::Index c = 0; c < 20; ++c ) { grid( r, c ) = -1000.0f + 100.0f * r + 5.0f * c; }
  }

  CompressionConfig config;
  config.accuracy = 0.01f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( PredictiveQuantisationTest, betterThanRawZstdOnSmoothTerrain )
{
  GridMapf grid = generateSmoothTerrain( 100, 100 );

  CompressionConfig pred_config;
  pred_config.accuracy = 0.001f;
  pred_config.method = CompressionMethod::PredictiveQuantisation;
  CompressedLayer pred_result = compress( grid, pred_config );

  CompressionConfig raw_config;
  raw_config.accuracy = 0.001f;
  raw_config.method = CompressionMethod::RawZstd;
  CompressedLayer raw_result = compress( grid, raw_config );

  // PredictiveQuantisation should produce smaller output on smooth terrain
  EXPECT_LT( pred_result.compressedSize(), raw_result.compressedSize() );
}

// ═══════════════════════════════════════════════════════════════════════════
// RawZstd tests
// ═══════════════════════════════════════════════════════════════════════════

TEST( RawZstdTest, accuracyGuarantee )
{
  GridMapf grid = generateSmoothTerrain( 50, 50 );
  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::RawZstd;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( RawZstdTest, nanPreservation )
{
  GridMapf grid = generateWithNanBorder( 20, 20 );
  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::RawZstd;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( RawZstdTest, allNan )
{
  GridMapf grid( 10, 10 );
  grid.setConstant( UnknownValue );

  CompressionConfig config;
  config.method = CompressionMethod::RawZstd;
  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  for ( Eigen::Index r = 0; r < 10; ++r ) {
    for ( Eigen::Index c = 0; c < 10; ++c ) {
      EXPECT_TRUE( IsUnknownValue( reconstructed( r, c ) ) );
    }
  }
}

TEST( RawZstdTest, allKnown )
{
  std::mt19937 gen( 42 );
  std::uniform_real_distribution<float> dist( -10.0f, 10.0f );
  GridMapf grid( 30, 30 );
  for ( Eigen::Index r = 0; r < 30; ++r ) {
    for ( Eigen::Index c = 0; c < 30; ++c ) { grid( r, c ) = dist( gen ); }
  }

  CompressionConfig config;
  config.accuracy = 0.01f;
  config.method = CompressionMethod::RawZstd;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( RawZstdTest, emptyGrid )
{
  GridMapf grid( 0, 0 );

  CompressionConfig config;
  config.method = CompressionMethod::RawZstd;
  CompressedLayer compressed = compress( grid, config );
  EXPECT_EQ( compressed.rows, 0 );
  EXPECT_EQ( compressed.cols, 0 );

  GridMapf reconstructed = decompress( compressed );
  EXPECT_EQ( reconstructed.rows(), 0 );
  EXPECT_EQ( reconstructed.cols(), 0 );
}

TEST( RawZstdTest, constantGrid )
{
  GridMapf grid( 50, 50 );
  grid.setConstant( 42.0f );

  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::RawZstd;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
}

TEST( RawZstdTest, largeGrid )
{
  GridMapf grid = generateSmoothTerrain( 200, 200 );
  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::RawZstd;

  CompressedLayer compressed = compress( grid, config );
  GridMapf reconstructed = decompress( compressed );

  verifyAccuracy( grid, reconstructed, config.accuracy );
  EXPECT_LT( compressed.compressedSize(), compressed.uncompressedSize() );
}

// ═══════════════════════════════════════════════════════════════════════════
// Common tests
// ═══════════════════════════════════════════════════════════════════════════

TEST( CompressionTest, invalidAccuracyThrows )
{
  GridMapf grid( 5, 5 );
  grid.setConstant( 1.0f );

  CompressionConfig config;
  config.accuracy = 0.0f;
  EXPECT_THROW( compress( grid, config ), std::invalid_argument );

  config.accuracy = -1.0f;
  EXPECT_THROW( compress( grid, config ), std::invalid_argument );
}
