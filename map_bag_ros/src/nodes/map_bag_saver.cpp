//
// Created by stefan on 20.11.24.
//

#include "map_bag_ros/map_bag_publisher.hpp"
#include "map_bag_ros/message_conversions/map.hpp"
#include <filesystem>
#include <fstream>
#include <map_bag/io.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace map_bag_ros;
using namespace map_bag_msgs::srv;
using namespace std::chrono_literals;

int main( int argc, char **argv )
{
  std::vector<std::string> args = rclcpp::init_and_remove_ros_arguments( argc, argv );
  bool as_csv = false;
  for ( size_t i = 1; i < args.size(); ++i ) {
    if ( args[i] == "--csv" ) {
      as_csv = true;
      args.erase( args.begin() + i );
      --i;
    }
  }
  if ( args.size() < 3 ) {
    std::cout << "Usage: map_bag_saver /map_bag_namespace ns/to/mapbag.mapbag [map_id map_id ...]"
              << std::endl;
    std::cout << "If map_id is provided, only the maps with the given IDs will be saved."
              << std::endl;
    return 0;
  }
  rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared( "map_bag_saver" );

  struct ShutdownGuard {
    ~ShutdownGuard() { rclcpp::shutdown(); }
  } shutdown_guard;

  // Resolve as a topic name to match how MapBagPublisher resolves the namespace it advertises on.
  std::string ns = node->get_node_topics_interface()->resolve_topic_name( args[1] );
  std::string service = ns + "/get_map_bag";
  std::cout << "Requesting map bag from " << ns << std::endl;
  rclcpp::Client<GetMapBag>::SharedPtr get_map_bag_client_ =
      node->create_client<GetMapBag>( service );
  auto start = std::chrono::steady_clock::now();
  while ( !get_map_bag_client_->service_is_ready() ) {
    rclcpp::spin_some( node );
    if ( !rclcpp::ok() )
      return 1;
    if ( std::chrono::steady_clock::now() - start > 30s ) {
      std::cerr << "Service '" << service << "' did not become available within 30s." << std::endl;
      return 1;
    }
  }
  // The request is dropped if it is sent before discovery matched the client to the service.
  if ( !get_map_bag_client_->wait_for_service( 30s ) ) {
    std::cerr << "Service '" << service << "' did not become available within 30s." << std::endl;
    return 1;
  }
  auto future = get_map_bag_client_->async_send_request( std::make_shared<GetMapBag::Request>() );
  std::cout << "Waiting for map bag..." << std::endl;
  if ( rclcpp::spin_until_future_complete( node, future, 30s ) != rclcpp::FutureReturnCode::SUCCESS ) {
    std::cerr << "No response from '" << service << "' within 30s." << std::endl;
    return 1;
  }
  auto response = future.get();
  std::cout << "Received map bag." << std::endl;

  std::string path = args[2];
  map_bag::MapBag::SharedPtr map_bag =
      map_bag_ros::message_conversions::msgToMapBag( response->map_bag );
  if ( args.size() > 3 ) {
    std::set<std::string> map_ids;
    for ( size_t i = 3; i < args.size(); ++i ) map_ids.insert( args[i] );
    auto writer = map_bag->lockForWrite();
    for ( auto it = map_bag->begin(); it != map_bag->end(); ++it ) {
      if ( !map_ids.count( it->first ) )
        writer->removeMap( it->second );
    }
    writer.reset();
    if ( map_bag->empty() ) {
      std::cerr << "No maps with the given IDs were found in the map bag." << std::endl;
      return 1;
    }
    if ( map_bag->size() < map_ids.size() ) {
      std::cerr << "Some of the given map IDs were not found in the map bag." << std::endl;
    }
  }
  if ( std::filesystem::exists( path ) ) {
    std::cerr << "File '" << path << "' already exists. Overwrite? (y/n) ";
    std::string answer;
    std::getline( std::cin, answer );
    if ( answer != "y" && answer != "Y" ) {
      std::cout << "Aborting." << std::endl;
      return 0;
    }
  }

  if ( as_csv ) {
    if ( map_bag->size() != 1 ) {
      std::cerr << "Cannot save as CSV: map bag contains " << map_bag->size()
                << " maps. Specify a single map ID." << std::endl;
      return 1;
    }
    auto writer = map_bag->lockForRead();
    auto map = map_bag->begin()->second;
    auto elevation = map->elevation();
    std::ofstream stream( path );
    stream << std::fixed << std::setprecision( 5 );
    for ( Eigen::Index r = 0; r < elevation.rows(); ++r ) {
      for ( Eigen::Index c = 0; c < elevation.cols(); ++c ) {
        if ( c > 0 )
          stream << ",";
        stream << elevation( r, c );
      }
      stream << "\n";
    }
    stream.close();
  } else {
    std::ofstream stream( path, std::ios::binary );
    map_bag::io::writeToStream( *map_bag, stream );
    stream.close();
  }
  std::cout << "Mapbag with " << map_bag->size() << " maps saved to: " << path << std::endl;

  return 0;
}
