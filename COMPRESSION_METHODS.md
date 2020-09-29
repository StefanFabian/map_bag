# Layer Compression

`map_bag::compression` provides two lossy compression methods for float grid layers.
Unknown cells are preserved exactly, and the error of known cells is bounded by the configured `accuracy`.
Compression is disabled by default.

## Choosing a method

Use `PredictiveQuantisation` (the default method) unless decompression time matters more than size.
It usually produces smaller output, while `RawZstd` decompresses 1.4 to 2.7 times faster. `RawZstd` catches up in size
on flat terrain and when `accuracy` is coarser than the noise.

For both methods, the maximum error is `accuracy / 2` plus float rounding of at most 1 ULP of the value.
`accuracy` is given in the unit of the layer, e.g. meters for elevation.

## Usage

`CompressionSettings` holds a default and optional overrides per layer:

```cpp
using namespace map_bag::compression;

map_bag_ros::message_conversions::CompressionSettings settings;
settings.default_config = CompressionConfig( CompressionMethod::PredictiveQuantisation, 0.001f );
settings.per_layer["step"] = CompressionConfig( CompressionMethod::PredictiveQuantisation, 0.01f );

map_bag_ros::MapBagPublisher publisher( node, "map_bag", map_bag, { "elevation", "step" }, settings );
```

## Compression ratios

Results of `benchmark_compression` on synthetic 200x200 grids. Ratios depend strongly on sensor noise, so measure on
your own maps before relying on them.

| Terrain (`accuracy = 0.001`)        | PredictiveQuantisation | RawZstd |
| ----------------------------------- | ---------------------- | ------- |
| Smooth slope, 2 cm noise            | 3.0x                   | 2.0x    |
| 30 cm bumps, 1 cm noise             | 3.4x                   | 2.5x    |
| Flat floor, 1 cm noise              | 3.6x                   | 3.5x    |
| Mostly unknown, 2 cm noise          | 12.9x                  | 9.6x    |

| `accuracy` (smooth slope, 2 cm noise) | PredictiveQuantisation | RawZstd |
| ------------------------------------- | ---------------------- | ------- |
| 0.0001                                | 2.2x                   | 1.4x    |
| 0.001                                 | 3.0x                   | 2.0x    |
| 0.01                                  | 5.1x                   | 3.8x    |
| 0.1                                   | 13.0x                  | 14.4x   |

An `accuracy` well below the sensor noise mostly stores noise.

## How it works

- `RawZstd` rounds each value to a multiple of `accuracy` and compresses the resulting floats with zstd.
- `PredictiveQuantisation` stores the unknown cells as a separate run-length encoded mask and converts known values to
  integer multiples of `accuracy` above the layer minimum. Each integer is predicted from its neighbours with the Median
  Edge Detector of [JPEG-LS](https://en.wikipedia.org/wiki/Lossless_JPEG#LOCO-I_algorithm), and only the prediction
  errors are compressed with zstd. Neighbouring cells with similar values yield small errors, which compress well.
