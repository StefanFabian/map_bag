//
// Created by Stefan Fabian on 08.07.24.
//

#include "map_bag_ros/map_bag_publisher.hpp"
#include "map_bag_ros/message_conversions/map.hpp"
#include <fstream>
#include <map_bag/io.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace map_bag_ros;

int main( int argc, char **argv )
{
  std::vector<std::string> args = rclcpp::init_and_remove_ros_arguments( argc, argv );
  if ( args.size() < 2 ) {
    std::cout << "Usage: map_bag_viewer path/to/map.bag" << std::endl;
    return 0;
  }
  std::string path = args[1];
  std::cout << "Loading map bag from " << path << std::endl;
  std::ifstream stream( path );
  map_bag::MapBag::SharedPtr map_bag = map_bag::io::loadFromStream( stream );
  for ( const auto &[_, map] : *map_bag ) { map->setTimestamp( map_bag::clock::now() ); }
  stream.close();
  rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared( "map_bag_viewer" );
  MapBagPublisher publisher( *node, "/map_bag", map_bag );
  std::cout << "Map loaded. Publishing on " << publisher.ns() << std::endl;
  rclcpp::spin( node );
  rclcpp::shutdown();
  return 0;
}
