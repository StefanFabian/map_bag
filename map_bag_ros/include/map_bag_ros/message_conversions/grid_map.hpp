#ifndef MAP_BAG_ROS_MESSAGE_CONVERSIONS_GRID_MAP_H
#define MAP_BAG_ROS_MESSAGE_CONVERSIONS_GRID_MAP_H

#include <map_bag/map_bag.hpp>

#include <cassert>
#include <chrono>
#include <cmath>
#include <hector_math/helpers/eigen.h>
#include <hector_math_ros/message_conversions/gridmap_msgs.hpp>
#include <memory>
#include <rclcpp/time.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <stdexcept>
#include <string>

namespace map_bag_ros
{

/*!
 * IMPORTANT: map_bag_ros does not depend on grid_map_msgs.
 * To use this header, your package has to depend on grid_map_msgs.
 */
namespace message_conversions
{

template<typename EigenType, typename MultiArrayMessageType>
bool copyEigenToMultiArrayMessage( const EigenType &e, MultiArrayMessageType &m )
{
  m.layout.dim.resize( 2 );
  m.layout.dim[0].stride = e.size();
  m.layout.dim[0].size = e.outerSize();
  m.layout.dim[1].stride = e.innerSize();
  m.layout.dim[1].size = e.innerSize();

  if ( e.IsRowMajor ) {
    m.layout.dim[0].label = "row_index";
    m.layout.dim[1].label = "column_index";
  } else {
    m.layout.dim[0].label = "column_index";
    m.layout.dim[1].label = "row_index";
  }

  m.data.insert( m.data.begin() + m.layout.data_offset, e.data(), e.data() + e.size() );
  return true;
}

inline map_bag::Heightmap::SharedPtr msgToHeightmap( const grid_map_msgs::msg::GridMap &msg,
                                                     const std::string &layer )
{
  using map_bag::Heightmap;
  using namespace hector_math;
  size_t index = 0;
  for ( ; index < msg.layers.size(); ++index ) {
    if ( msg.layers[index] == layer )
      break;
  }
  if ( index == msg.layers.size() ) {
    throw std::out_of_range( "GridMap message doesn't have layer '" + layer + "'." );
  }
  GridMap<float> map = hector_math::msgToGridMap<float>( msg.data[index], msg.outer_start_index,
                                                         msg.inner_start_index );
  assert( std::abs( msg.info.pose.position.z ) < 1E-4 && "Expected grid map pose z to be 0." );
  Vector2d position( msg.info.pose.position.x, msg.info.pose.position.y );

  return std::make_shared<Heightmap>( map, msg.info.resolution, position, msg.header.frame_id,
                                      map_bag::clock::time_point( std::chrono::nanoseconds(
                                          rclcpp::Time( msg.header.stamp ).nanoseconds() ) ) );
}

inline grid_map_msgs::msg::GridMap mapToGridMapMsg( const map_bag::Map::ConstSharedPtr &hm,
                                                    const std::string &layer = "elevation" )
{
  using namespace hector_math;
  const auto &map_layer = hm->getLayer( layer );
  grid_map_msgs::msg::GridMap msg;
  msg.header.frame_id = hm->frame();
  msg.header.stamp = rclcpp::Time(
      std::chrono::duration_cast<std::chrono::nanoseconds>( hm->timestamp().time_since_epoch() )
          .count() );
  msg.info.resolution = map_layer->resolution();
  msg.info.length_x = map_layer->rows() * map_layer->resolution();
  msg.info.length_y = map_layer->cols() * map_layer->resolution();
  const Vector2d &pos = hm->origin2D();
  msg.info.pose.position.x = pos.x();
  msg.info.pose.position.y = pos.y();
  msg.info.pose.position.z = 0;
  msg.info.pose.orientation.w = 1.f;
  msg.info.pose.orientation.x = 0.f;
  msg.info.pose.orientation.y = 0.f;
  msg.info.pose.orientation.z = 0.f;

  msg.layers.push_back( layer );
  msg.basic_layers.push_back( layer );

  msg.data.clear();
  std_msgs::msg::Float32MultiArray data;
  const GridMap<float> &map = map_layer->data();
  using hector_math::eigen::flip;
  copyEigenToMultiArrayMessage( flip( map ).eval(), data );
  msg.data.push_back( data );

  return msg;
}

inline void addLayerToMsg( grid_map_msgs::msg::GridMap &msg,
                           const map_bag::HeightmapRef::ConstSharedPtr &hm, const std::string &name,
                           bool basic_layer = false )
{
  using namespace hector_math;
  msg.layers.push_back( name );
  if ( basic_layer ) {
    msg.basic_layers.push_back( name );
  }
  std_msgs::msg::Float32MultiArray data;
  GridMap<float> map = hm->elevation();
  using hector_math::eigen::flip;
  copyEigenToMultiArrayMessage( flip( map ).eval(), data );
  msg.data.push_back( data );
}
} // namespace message_conversions
} // namespace map_bag_ros

#endif // MAP_BAG_ROS_MESSAGE_CONVERSIONS_GRID_MAP_H
