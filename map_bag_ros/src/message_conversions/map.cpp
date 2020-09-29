//
// Created by stefan on 05.06.24.
//

#include "map_bag_ros/message_conversions/map.hpp"
#include <map_bag/edit/map_bag_writer.hpp>

#include <cstring>

namespace map_bag_ros
{

namespace
{

// ── PredictiveQuantisation blob encoding ────────────────────────────────────
// Format: [value_offset: 4B float LE][mask_size: 4B uint32 LE][mask: N bytes][data: rest]

std::vector<uint8_t> encodePredictiveBlob( const map_bag::compression::CompressedLayer &cl )
{
  std::vector<uint8_t> blob;
  const size_t header_size = sizeof( float ) + sizeof( uint32_t );
  blob.reserve( header_size + cl.validity_mask.size() + cl.data.size() );
  blob.resize( header_size );

  std::memcpy( blob.data(), &cl.value_offset, sizeof( float ) );
  uint32_t mask_size = static_cast<uint32_t>( cl.validity_mask.size() );
  std::memcpy( blob.data() + sizeof( float ), &mask_size, sizeof( uint32_t ) );

  blob.insert( blob.end(), cl.validity_mask.begin(), cl.validity_mask.end() );
  blob.insert( blob.end(), cl.data.begin(), cl.data.end() );
  return blob;
}

map_bag::compression::CompressedLayer
decodePredictiveBlob( const std::vector<uint8_t> &data, int32_t rows, int32_t cols, float accuracy )
{
  using map_bag::compression::CompressedLayer;
  using map_bag::compression::CompressionMethod;

  CompressedLayer cl;
  cl.rows = rows;
  cl.cols = cols;
  cl.accuracy = accuracy;
  cl.method = CompressionMethod::PredictiveQuantisation;

  const size_t header_size = sizeof( float ) + sizeof( uint32_t );
  if ( data.size() < header_size )
    throw std::runtime_error( "PredictiveQuantisation blob too small" );

  std::memcpy( &cl.value_offset, data.data(), sizeof( float ) );
  uint32_t mask_size;
  std::memcpy( &mask_size, data.data() + sizeof( float ), sizeof( uint32_t ) );

  if ( mask_size > data.size() - header_size )
    throw std::runtime_error( "PredictiveQuantisation validity mask exceeds blob size" );

  size_t pos = header_size;
  cl.validity_mask.assign( data.begin() + pos, data.begin() + pos + mask_size );
  pos += mask_size;
  cl.data.assign( data.begin() + pos, data.end() );
  return cl;
}

// ── Encode/decode helpers ───────────────────────────────────────────────────

void encodeLayerData( map_bag_msgs::msg::MapLayer &msg, Eigen::Ref<const hector_math::GridMapf> grid,
                      const std::optional<map_bag::compression::CompressionConfig> &config )
{
  using namespace map_bag::compression;

  if ( !config ) {
    // NONE: raw float32 bytes
    msg.compression_method = map_bag_msgs::msg::MapLayer::COMPRESSION_NONE;
    msg.data.resize( grid.rows() * grid.cols() * sizeof( float ) );
    Eigen::Map<hector_math::GridMapf>( reinterpret_cast<float *>( msg.data.data() ), grid.rows(),
                                       grid.cols() ) = grid;
  } else {
    auto compressed = compress( grid, *config );
    msg.compression_accuracy = config->accuracy;
    switch ( config->method ) {
    case CompressionMethod::RawZstd:
      msg.compression_method = map_bag_msgs::msg::MapLayer::COMPRESSION_ZSTD;
      msg.data = std::move( compressed.data );
      break;
    case CompressionMethod::PredictiveQuantisation:
      msg.compression_method = map_bag_msgs::msg::MapLayer::COMPRESSION_PREDICTIVE_QUANTISATION;
      msg.data = encodePredictiveBlob( compressed );
      break;
    }
  }
}

} // namespace

// ── Decoding (public) ─────────────────────────────────────────────────────

hector_math::GridMapf message_conversions::decodeLayerData( const map_bag_msgs::msg::MapLayer &msg )
{
  using namespace map_bag::compression;

  switch ( msg.compression_method ) {
  case map_bag_msgs::msg::MapLayer::COMPRESSION_NONE: {
    const auto *floats = reinterpret_cast<const float *>( msg.data.data() );
    return Eigen::Map<const hector_math::GridMapf>( floats, msg.rows, msg.cols );
  }
  case map_bag_msgs::msg::MapLayer::COMPRESSION_ZSTD: {
    CompressedLayer cl;
    cl.rows = msg.rows;
    cl.cols = msg.cols;
    cl.accuracy = msg.compression_accuracy;
    cl.method = CompressionMethod::RawZstd;
    cl.data = msg.data;
    return decompress( cl );
  }
  case map_bag_msgs::msg::MapLayer::COMPRESSION_PREDICTIVE_QUANTISATION: {
    auto cl = decodePredictiveBlob( msg.data, msg.rows, msg.cols, msg.compression_accuracy );
    return decompress( cl );
  }
  default:
    throw std::runtime_error( "Unknown compression method: " +
                              std::to_string( msg.compression_method ) );
  }
}

void message_conversions::compressLayerData(
    map_bag_msgs::msg::MapLayer &msg,
    const std::optional<map_bag::compression::CompressionConfig> &config )
{
  // If there's no config or the data is already compressed, there's nothing to do.
  if ( !config || msg.compression_method != map_bag_msgs::msg::MapLayer::COMPRESSION_NONE )
    return;
  // encodeLayerData reads the grid fully before overwriting msg.data, but copy into an independent
  // grid to keep that ordering an implementation detail rather than a correctness dependency.
  const auto *floats = reinterpret_cast<const float *>( msg.data.data() );
  hector_math::GridMapf grid = Eigen::Map<const hector_math::GridMapf>( floats, msg.rows, msg.cols );
  encodeLayerData( msg, grid, config );
}

// ── Message → internal types ────────────────────────────────────────────────

map_bag::WritableMapLayer::SharedPtr msgToMapLayer( const map_bag::Map *map,
                                                    const map_bag_msgs::msg::MapLayer &msg )
{
  hector_math::GridMapf grid = message_conversions::decodeLayerData( msg );
  // Reconstruct resolution factor from per-layer resolution
  if ( msg.resolution > 0 && map->resolution() > 0 ) {
    int resolution_factor = static_cast<int>( std::round( msg.resolution / map->resolution() ) );
    if ( resolution_factor > 1 ) {
      return std::make_shared<map_bag::WritableMapLayer>( map, msg.name, grid,
                                                          map_bag::UnknownValue, resolution_factor );
    }
  }
  return std::make_shared<map_bag::WritableMapLayer>( map, msg.name, grid );
}

map_bag::Map::SharedPtr message_conversions::msgToMap( const map_bag_msgs::msg::Map &msg )
{
  using map_bag::Map;
  using namespace hector_math;
  auto it = std::find_if( msg.layers.begin(), msg.layers.end(),
                          []( const auto &layer ) { return layer.name == "elevation"; } );
  if ( it == msg.layers.end() )
    throw std::out_of_range( "Map message doesn't have an elevation layer." );
  GridMapf mapped_data = message_conversions::decodeLayerData( *it );
  Vector3d origin( msg.origin.x, msg.origin.y, msg.origin.z );

  auto result = std::make_shared<Map>( mapped_data, origin, msg.resolution, msg.header.frame_id,
                                       msg.gradient_x, msg.gradient_y );
  result->_setId( msg.id );
  for ( const auto &layer : msg.layers ) {
    if ( layer.name == "elevation" )
      continue;
    result->_addLayer( msgToMapLayer( result.get(), layer ) );
  }
  result->setTimestamp( map_bag::clock::time_point(
      std::chrono::nanoseconds( rclcpp::Time( msg.header.stamp ).nanoseconds() ) ) );
  return result;
}

hector_math::GridMap<float> message_conversions::msgToGridMap( const map_bag_msgs::msg::Map &msg,
                                                               const std::string &layer_name )
{
  using namespace hector_math;
  auto it = std::find_if( msg.layers.begin(), msg.layers.end(),
                          [&layer_name]( const auto &layer ) { return layer.name == layer_name; } );
  if ( it == msg.layers.end() )
    throw std::out_of_range( "Map message doesn't have a layer with name '%s'." + layer_name );
  return decodeLayerData( *it );
}

map_bag::MapBag::SharedPtr message_conversions::msgToMapBag( const map_bag_msgs::msg::MapBag &msg )
{
  using namespace map_bag;
  auto result = std::make_shared<MapBag>( msg.resolution, msg.header.frame_id );
  MapBagWriter::UniquePtr writer = result->lockForWrite();
  for ( const auto &map_msg : msg.maps ) { writer->addMap( msgToMap( map_msg ) ); }
  return result;
}

// ── Internal types → message ────────────────────────────────────────────────

map_bag_msgs::msg::MapLayer
message_conversions::mapLayerToMsg( const map_bag::MapLayer::ConstSharedPtr &layer )
{
  map_bag_msgs::msg::MapLayer msg;
  msg.name = layer->name();
  msg.rows = layer->rows();
  msg.cols = layer->cols();
  msg.resolution = layer->resolution();
  msg.compression_method = map_bag_msgs::msg::MapLayer::COMPRESSION_NONE;
  const auto &data = layer->data();
  const auto *bytes = reinterpret_cast<const uint8_t *>( data.data() );
  msg.data.assign( bytes, bytes + data.rows() * data.cols() * sizeof( float ) );
  return msg;
}

map_bag_msgs::msg::MapLayer
message_conversions::mapLayerToMsg( const map_bag::MapLayer::ConstSharedPtr &layer,
                                    const map_bag::compression::CompressionConfig &config )
{
  map_bag_msgs::msg::MapLayer msg;
  msg.name = layer->name();
  msg.rows = layer->rows();
  msg.cols = layer->cols();
  msg.resolution = layer->resolution();
  encodeLayerData( msg, layer->data(), config );
  return msg;
}

map_bag_msgs::msg::MapLayer message_conversions::mapLayerBlockToMsg(
    const std::string &name, double resolution, Eigen::Ref<const hector_math::GridMapf> block,
    int32_t offset_row, int32_t offset_col,
    const std::optional<map_bag::compression::CompressionConfig> &config )
{
  map_bag_msgs::msg::MapLayer msg;
  msg.name = name;
  msg.resolution = resolution;
  msg.update_offset_row = offset_row;
  msg.update_offset_col = offset_col;
  msg.rows = static_cast<int32_t>( block.rows() );
  msg.cols = static_cast<int32_t>( block.cols() );
  encodeLayerData( msg, block, config );
  return msg;
}

map_bag_msgs::msg::Map message_conversions::mapToMapMsg( const map_bag::Map::ConstSharedPtr &map,
                                                         const std::set<std::string> &layers,
                                                         const CompressionSettings &compression )
{
  using namespace hector_math;
  map_bag_msgs::msg::Map msg;
  msg.header.frame_id = map->frame();
  msg.header.stamp = rclcpp::Time(
      std::chrono::duration_cast<std::chrono::nanoseconds>( map->timestamp().time_since_epoch() )
          .count() );
  msg.id = map->id();
  msg.resolution = map->resolution();
  msg.rows = map->elevation().rows();
  msg.cols = map->elevation().cols();
  const Vector3d &pos = map->origin();
  msg.origin.x = pos.x();
  msg.origin.y = pos.y();
  msg.origin.z = pos.z();
  msg.gradient_x = map->gradientX();
  msg.gradient_y = map->gradientY();

  auto encodeLayer = [&compression]( const map_bag::MapLayer::ConstSharedPtr &layer ) {
    auto config = compression.configForLayer( layer->name() );
    if ( config )
      return mapLayerToMsg( layer, *config );
    return mapLayerToMsg( layer );
  };

  if ( layers.empty() ) {
    for ( const auto &[_, layer_base] : map->layers() ) {
      auto layer = std::dynamic_pointer_cast<const map_bag::MapLayer>( layer_base );
      if ( !layer )
        continue;
      msg.layers.push_back( encodeLayer( layer ) );
    }
  } else {
    msg.layers.push_back( encodeLayer( map->elevationLayer() ) );
    for ( const auto &layer_name : layers ) {
      if ( !map->hasLayer( layer_name ) || layer_name == "elevation" )
        continue;
      const auto &layer = map->getLayer( layer_name );
      msg.layers.push_back( encodeLayer( layer ) );
    }
  }
  return msg;
}

map_bag_msgs::msg::MapBag
message_conversions::mapBagToMapBagMsg( const map_bag::MapBag::ConstSharedPtr &map_bag,
                                        const std::set<std::string> &layers,
                                        const CompressionSettings &compression )
{
  using namespace hector_math;
  map_bag_msgs::msg::MapBag msg;
  msg.header.frame_id = map_bag->frame();
  msg.header.stamp = rclcpp::Time(
      std::chrono::duration_cast<std::chrono::nanoseconds>( map_bag->timestamp().time_since_epoch() )
          .count() );
  msg.resolution = map_bag->resolution();
  if ( layers.empty() ) {
    msg.layers = map_bag->getLayerNames();
  } else {
    msg.layers.assign( layers.begin(), layers.end() );
    // Elevation layer is required
    if ( layers.find( "elevation" ) == layers.end() )
      msg.layers.push_back( "elevation" );
  }
  for ( const auto &[_, map] : *map_bag ) {
    msg.maps.push_back( mapToMapMsg( map, layers, compression ) );
  }
  return msg;
}
} // namespace map_bag_ros
