//
// Created by Stefan Fabian on 19.02.26.
//

#include <benchmark/benchmark.h>
#include <cmath>
#include <map_bag/_internal/defs.hpp>
#include <map_bag/compression/layer_compressor.hpp>
#include <random>

using namespace map_bag;
using namespace map_bag::compression;
using namespace hector_math;

// ── Terrain generators ──────────────────────────────────────────────────────

enum TerrainType : int { Smooth = 0, Rough = 1, Indoor = 2, Sparse = 3 };

static GridMapf generateTerrain( Eigen::Index rows, Eigen::Index cols, TerrainType type )
{
  std::mt19937 gen( 42 );
  GridMapf grid( rows, cols );

  switch ( type ) {
  case Smooth: {
    std::normal_distribution<float> noise( 0.0f, 0.02f );
    for ( Eigen::Index r = 0; r < rows; ++r ) {
      for ( Eigen::Index c = 0; c < cols; ++c ) {
        grid( r, c ) = 5.0f + 0.01f * r + 0.005f * c + noise( gen );
      }
    }
    break;
  }
  case Rough: {
    std::normal_distribution<float> noise( 0.0f, 0.01f );
    for ( Eigen::Index r = 0; r < rows; ++r ) {
      for ( Eigen::Index c = 0; c < cols; ++c ) {
        // Bumps with 15 cm standard deviation and a period of about 40 x 60 cells
        grid( r, c ) = 10.0f + 0.3f * std::sin( 0.15f * r ) * std::cos( 0.1f * c ) + noise( gen );
      }
    }
    break;
  }
  case Indoor: {
    std::normal_distribution<float> noise( 0.0f, 0.01f );
    for ( Eigen::Index r = 0; r < rows; ++r ) {
      for ( Eigen::Index c = 0; c < cols; ++c ) { grid( r, c ) = 0.0f + noise( gen ); }
    }
    break;
  }
  case Sparse: {
    std::normal_distribution<float> noise( 0.0f, 0.02f );
    float cx = rows / 2.0f;
    float cy = cols / 2.0f;
    float radius = std::min( rows, cols ) / 4.0f;
    for ( Eigen::Index r = 0; r < rows; ++r ) {
      for ( Eigen::Index c = 0; c < cols; ++c ) {
        float dx = r - cx;
        float dy = c - cy;
        if ( dx * dx + dy * dy <= radius * radius ) {
          grid( r, c ) = 3.0f + 0.01f * r + noise( gen );
        } else {
          grid( r, c ) = UnknownValue;
        }
      }
    }
    break;
  }
  }
  return grid;
}

static const char *terrainName( TerrainType type )
{
  switch ( type ) {
  case Smooth:
    return "smooth";
  case Rough:
    return "rough";
  case Indoor:
    return "indoor";
  case Sparse:
    return "sparse";
  default:
    return "unknown";
  }
}

// ── PredictiveQuantisation benchmarks ───────────────────────────────────────

static void compressPredictiveQuantisation( benchmark::State &state )
{
  const auto size = static_cast<Eigen::Index>( state.range( 0 ) );
  const auto type = static_cast<TerrainType>( state.range( 1 ) );
  GridMapf grid = generateTerrain( size, size, type );

  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::PredictiveQuantisation;

  CompressedLayer compressed;
  for ( auto _ : state ) {
    compressed = compress( grid, config );
    benchmark::DoNotOptimize( compressed );
  }

  state.counters["ratio"] =
      static_cast<double>( compressed.uncompressedSize() ) / compressed.compressedSize();
  state.counters["compressed_bytes"] = compressed.compressedSize();
  state.SetLabel( terrainName( type ) );
}

static void decompressPredictiveQuantisation( benchmark::State &state )
{
  const auto size = static_cast<Eigen::Index>( state.range( 0 ) );
  const auto type = static_cast<TerrainType>( state.range( 1 ) );
  GridMapf grid = generateTerrain( size, size, type );

  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::PredictiveQuantisation;
  CompressedLayer compressed = compress( grid, config );

  for ( auto _ : state ) {
    GridMapf result = decompress( compressed );
    benchmark::DoNotOptimize( result );
  }

  state.counters["ratio"] =
      static_cast<double>( compressed.uncompressedSize() ) / compressed.compressedSize();
  state.SetLabel( terrainName( type ) );
}

// ── RawZstd benchmarks ──────────────────────────────────────────────────────

static void compressRawZstd( benchmark::State &state )
{
  const auto size = static_cast<Eigen::Index>( state.range( 0 ) );
  const auto type = static_cast<TerrainType>( state.range( 1 ) );
  GridMapf grid = generateTerrain( size, size, type );

  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::RawZstd;

  CompressedLayer compressed;
  for ( auto _ : state ) {
    compressed = compress( grid, config );
    benchmark::DoNotOptimize( compressed );
  }

  state.counters["ratio"] =
      static_cast<double>( compressed.uncompressedSize() ) / compressed.compressedSize();
  state.counters["compressed_bytes"] = compressed.compressedSize();
  state.SetLabel( terrainName( type ) );
}

static void decompressRawZstd( benchmark::State &state )
{
  const auto size = static_cast<Eigen::Index>( state.range( 0 ) );
  const auto type = static_cast<TerrainType>( state.range( 1 ) );
  GridMapf grid = generateTerrain( size, size, type );

  CompressionConfig config;
  config.accuracy = 0.001f;
  config.method = CompressionMethod::RawZstd;
  CompressedLayer compressed = compress( grid, config );

  for ( auto _ : state ) {
    GridMapf result = decompress( compressed );
    benchmark::DoNotOptimize( result );
  }

  state.counters["ratio"] =
      static_cast<double>( compressed.uncompressedSize() ) / compressed.compressedSize();
  state.SetLabel( terrainName( type ) );
}

// ── Accuracy sweep ──────────────────────────────────────────────────────────

static void compressVaryingAccuracy( benchmark::State &state )
{
  GridMapf grid = generateTerrain( 200, 200, Smooth );
  float accuracy = static_cast<float>( state.range( 0 ) ) / 10000.0f;
  auto method = static_cast<CompressionMethod>( state.range( 1 ) );

  CompressionConfig config;
  config.accuracy = accuracy;
  config.method = method;

  CompressedLayer compressed;
  for ( auto _ : state ) {
    compressed = compress( grid, config );
    benchmark::DoNotOptimize( compressed );
  }

  state.counters["ratio"] =
      static_cast<double>( compressed.uncompressedSize() ) / compressed.compressedSize();
  std::string label = std::to_string( static_cast<int>( accuracy * 1000 ) ) + "mm/";
  label += ( method == CompressionMethod::PredictiveQuantisation ) ? "pred" : "raw";
  state.SetLabel( label );
}

// ── Register benchmarks ─────────────────────────────────────────────────────

// Args: (grid_size, terrain_type)
BENCHMARK( compressPredictiveQuantisation )
    ->Unit( benchmark::kMicrosecond )
    ->Args( { 50, Smooth } )
    ->Args( { 50, Rough } )
    ->Args( { 50, Indoor } )
    ->Args( { 50, Sparse } )
    ->Args( { 100, Smooth } )
    ->Args( { 100, Rough } )
    ->Args( { 100, Indoor } )
    ->Args( { 100, Sparse } )
    ->Args( { 200, Smooth } )
    ->Args( { 200, Rough } )
    ->Args( { 200, Indoor } )
    ->Args( { 200, Sparse } );

BENCHMARK( decompressPredictiveQuantisation )
    ->Unit( benchmark::kMicrosecond )
    ->Args( { 50, Smooth } )
    ->Args( { 100, Smooth } )
    ->Args( { 200, Smooth } )
    ->Args( { 200, Rough } )
    ->Args( { 200, Indoor } )
    ->Args( { 200, Sparse } );

BENCHMARK( compressRawZstd )
    ->Unit( benchmark::kMicrosecond )
    ->Args( { 50, Smooth } )
    ->Args( { 50, Rough } )
    ->Args( { 50, Indoor } )
    ->Args( { 50, Sparse } )
    ->Args( { 100, Smooth } )
    ->Args( { 100, Rough } )
    ->Args( { 100, Indoor } )
    ->Args( { 100, Sparse } )
    ->Args( { 200, Smooth } )
    ->Args( { 200, Rough } )
    ->Args( { 200, Indoor } )
    ->Args( { 200, Sparse } );

BENCHMARK( decompressRawZstd )
    ->Unit( benchmark::kMicrosecond )
    ->Args( { 50, Smooth } )
    ->Args( { 100, Smooth } )
    ->Args( { 200, Smooth } )
    ->Args( { 200, Rough } )
    ->Args( { 200, Indoor } )
    ->Args( { 200, Sparse } );

// Args: (accuracy * 10000, method)
BENCHMARK( compressVaryingAccuracy )
    ->Unit( benchmark::kMicrosecond )
    ->Args( { 1, static_cast<int>( CompressionMethod::PredictiveQuantisation ) } )
    ->Args( { 10, static_cast<int>( CompressionMethod::PredictiveQuantisation ) } )
    ->Args( { 100, static_cast<int>( CompressionMethod::PredictiveQuantisation ) } )
    ->Args( { 1000, static_cast<int>( CompressionMethod::PredictiveQuantisation ) } )
    ->Args( { 1, static_cast<int>( CompressionMethod::RawZstd ) } )
    ->Args( { 10, static_cast<int>( CompressionMethod::RawZstd ) } )
    ->Args( { 100, static_cast<int>( CompressionMethod::RawZstd ) } )
    ->Args( { 1000, static_cast<int>( CompressionMethod::RawZstd ) } );

BENCHMARK_MAIN();
