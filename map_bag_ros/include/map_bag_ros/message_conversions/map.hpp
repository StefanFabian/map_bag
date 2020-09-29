//
// Created by Stefan Fabian on 23.09.20.
//

#ifndef MAP_BAG_ROS_MESSAGE_CONVERSIONS_MAP_H
#define MAP_BAG_ROS_MESSAGE_CONVERSIONS_MAP_H

#include <map_bag/compression/layer_compressor.hpp>
#include <map_bag/map_bag.hpp>

#include <hector_math/helpers/eigen.h>
#include <hector_math/math/operations.h>
#include <hector_math_ros/message_conversions/geometry_msgs.hpp>
#include <map>
#include <map_bag_msgs/msg/map_bag.hpp>
#include <map_bag_msgs/msg/map_bag_update.hpp>
#include <optional>
#include <rclcpp/time.hpp>
#include <set>

namespace map_bag_ros
{

/*!
 * IMPORTANT: These conversion methods are provided as headers but the library does not depend on
 * the message types. Hence, make sure that your project depends on them if you use them.
 */
namespace message_conversions
{

map_bag::Map::SharedPtr msgToMap( const map_bag_msgs::msg::Map &msg );

hector_math::GridMap<float> msgToGridMap( const map_bag_msgs::msg::Map &msg,
                                          const std::string &layer = "elevation" );

map_bag::MapBag::SharedPtr msgToMapBag( const map_bag_msgs::msg::MapBag &msg );

/// Per-layer compression configuration. Key is layer name.
using LayerCompressionConfigs = std::map<std::string, map_bag::compression::CompressionConfig>;

/// Compression configuration for a publisher: a default config applied to all layers,
/// with optional per-layer overrides.
struct CompressionSettings {
  std::optional<map_bag::compression::CompressionConfig> default_config;
  LayerCompressionConfigs per_layer;

  CompressionSettings() = default;

  CompressionSettings( map_bag::compression::CompressionConfig default_config,
                       LayerCompressionConfigs per_layer = {} )
      : default_config( default_config ), per_layer( per_layer )
  {
  }

  std::optional<map_bag::compression::CompressionConfig> configForLayer( const std::string &name ) const
  {
    auto it = per_layer.find( name );
    if ( it != per_layer.end() )
      return it->second;
    return default_config;
  }
};

map_bag_msgs::msg::MapLayer mapLayerToMsg( const map_bag::MapLayer::ConstSharedPtr &layer );

map_bag_msgs::msg::MapLayer mapLayerToMsg( const map_bag::MapLayer::ConstSharedPtr &layer,
                                           const map_bag::compression::CompressionConfig &config );

/// Encode a grid block into a MapLayer message (used for incremental updates).
map_bag_msgs::msg::MapLayer
mapLayerBlockToMsg( const std::string &name, double resolution,
                    Eigen::Ref<const hector_math::GridMapf> block, int32_t offset_row,
                    int32_t offset_col,
                    const std::optional<map_bag::compression::CompressionConfig> &config = {} );

/// Decode the data field of a MapLayer message, handling compression transparently.
hector_math::GridMapf decodeLayerData( const map_bag_msgs::msg::MapLayer &msg );

/// Compress a MapLayer message that currently holds raw float32 data (COMPRESSION_NONE) in place.
/// No-op if config is empty or the layer is already compressed.
void compressLayerData( map_bag_msgs::msg::MapLayer &msg,
                        const std::optional<map_bag::compression::CompressionConfig> &config );

map_bag_msgs::msg::Map mapToMapMsg( const map_bag::Map::ConstSharedPtr &map,
                                    const std::set<std::string> &layers = { "elevation" },
                                    const CompressionSettings &compression = {} );

map_bag_msgs::msg::MapBag mapBagToMapBagMsg( const map_bag::MapBag::ConstSharedPtr &map_bag,
                                             const std::set<std::string> &layers = { "elevation" },
                                             const CompressionSettings &compression = {} );
} // namespace message_conversions
} // namespace map_bag_ros

#endif // MAP_BAG_ROS_MESSAGE_CONVERSIONS_MAP_H
