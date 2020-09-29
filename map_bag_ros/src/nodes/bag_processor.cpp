//
// Created by Stefan Fabian on 13.04.26 (Assisted by Antigravity).
//

#include "map_bag_ros/integrators/config.hpp"
#include "map_bag_ros/integrators/sensor.hpp"
#include "map_bag_ros/integrators/tf2_wavefront_integrator.hpp"
#include "map_bag_ros/map_bag_publisher.hpp"
#include "map_bag_ros/message_conversions/map.hpp"
#include "map_bag_ros/message_conversions/point_cloud.hpp"

#include <algorithm>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <yaml-cpp/yaml.h>

using namespace map_bag_ros;
using namespace std::chrono_literals;

struct QueuedCloud {
  QueuedCloud( const map_bag_ros::integrators::Sensor &s, sensor_msgs::msg::PointCloud2::SharedPtr c )
      : config( s ), cloud_msg( std::move( c ) )
  {
  }

  map_bag_ros::integrators::Sensor config;
  sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg;
};

void printHelp()
{
  std::cout << "Usage: bag_processor [bag_path] [options]\n"
            << "Options:\n"
            << "  --config <path>             Path to the configuration YAML file (Required)\n"
            << "  --output-timings <file>     Write individual integration timings to a CSV file\n"
            << "  --limit <N>                 Limit the number of integrated clouds\n"
            << "  --tf-timeout <seconds>      Max time to wait for a transform in bag-time\n"
            << "                              before dropping a cloud (Default: 1.0)\n"
            << "  -h, --help                  Show this help message" << std::endl;
}

int main( int argc, char **argv )
{
  std::vector<std::string> args = rclcpp::init_and_remove_ros_arguments( argc, argv );

  std::string bag_path;
  std::string config_path;
  std::string timings_path;
  size_t cloud_limit = 0;
  double tf_timeout_val = 1.0;

  for ( size_t i = 1; i < args.size(); ++i ) {
    if ( ( args[i] == "--config" ) && i + 1 < args.size() ) {
      config_path = args[++i];
    } else if ( args[i] == "--output-timings" && i + 1 < args.size() ) {
      timings_path = args[++i];
    } else if ( args[i] == "--limit" && i + 1 < args.size() ) {
      cloud_limit = std::stoull( args[++i] );
    } else if ( args[i] == "--tf-timeout" && i + 1 < args.size() ) {
      tf_timeout_val = std::stod( args[++i] );
    } else if ( args[i] == "--help" || args[i] == "-h" ) {
      printHelp();
      return 0;
    } else if ( bag_path.empty() && args[i][0] != '-' ) {
      bag_path = args[i];
    } else {
      std::cerr << "Unknown argument or missing value: " << args[i] << std::endl;
      printHelp();
      return 1;
    }
  }

  if ( bag_path.empty() ) {
    std::cerr << "Error: No bag path provided." << std::endl;
    printHelp();
    return 1;
  }
  if ( config_path.empty() ) {
    std::cerr << "Error: No configuration file provided." << std::endl;
    printHelp();
    return 1;
  }

  // Load config
  YAML::Node config;
  try {
    config = YAML::LoadFile( config_path );
  } catch ( const std::exception &e ) {
    std::cerr << "Failed to load config file: " << e.what() << std::endl;
    return 1;
  }

  if ( !config["sensors"] ) {
    std::cerr << "Error: Config file does not contain a 'sensors' key." << std::endl;
    return 1;
  }

  double resolution = config["resolution"].as<double>( 0.05 );
  std::string map_frame = config["map_frame"].as<std::string>( "map" );
  std::map<std::string, map_bag_ros::integrators::Sensor> topic_to_sensor;

  for ( const auto &entry : config["sensors"] ) {
    const auto &sensor_node = entry.second;
    if ( !sensor_node["topic"] || !sensor_node["type"] ) {
      std::cerr << "Warning: Skipping sensor entry missing 'topic' or 'type'." << std::endl;
      continue;
    }
    map_bag_ros::integrators::Sensor s;
    s.name = entry.first.as<std::string>();
    try {
      map_bag_ros::integrators::loadSensor( sensor_node, s );
    } catch ( const std::exception &e ) {
      std::cerr << "Error: Failed to load sensor: " << e.what() << std::endl;
      return 1;
    }
    topic_to_sensor[s.topic] = s;
  }

  map_bag::integrators::wavefront::WavefrontIntegratorSettings settings = {};
  map_bag_ros::integrators::loadWavefrontIntegratorSettings( config, settings );

  // ROS Node for setup (clock, logger, params)
  auto node = rclcpp::Node::make_shared( "bag_processor_node" );

  // MapBag and Integrator
  auto map_bag = std::make_shared<map_bag::MapBag>( resolution, map_frame );
  auto integrator =
      std::make_shared<integrators::Tf2WavefrontIntegrator>( node, map_bag, settings, 0s );

  // Bag Reader
  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag_path;
  // storage_id is left empty for auto-detection

  auto reader = rosbag2_transport::ReaderWriterFactory::make_reader( storage_options );
  try {
    reader->open( storage_options );
  } catch ( const std::exception &e ) {
    RCLCPP_ERROR( node->get_logger(), "Failed to open bag '%s': %s", bag_path.c_str(), e.what() );
    return 1;
  }

  auto metadata = reader->get_metadata();
  size_t total_sensor_messages = 0;
  for ( const auto &topic : metadata.topics_with_message_count ) {
    if ( topic_to_sensor.count( topic.topic_metadata.name ) > 0 ) {
      total_sensor_messages += topic.message_count;
    }
  }
  size_t target =
      cloud_limit > 0 ? std::min( cloud_limit, total_sensor_messages ) : total_sensor_messages;

  rclcpp::Serialization<sensor_msgs::msg::PointCloud2> pc_serializer;
  rclcpp::Serialization<tf2_msgs::msg::TFMessage> tf_serializer;

  std::deque<QueuedCloud> cloud_queue;
  std::vector<double> timings;
  size_t sensor_msg_count = 0;
  size_t dropped = 0;

  auto start_wall_time = map_bag::clock::now();

  RCLCPP_INFO( node->get_logger(), "Starting bag processing..." );

  while ( reader->has_next() ) {
    auto message = reader->read_next();

    if ( message->topic_name == "/tf" || message->topic_name == "/tf_static" ) {
      auto tf_msg = std::make_shared<tf2_msgs::msg::TFMessage>();
      try {
        rclcpp::SerializedMessage serialized_msg( *message->serialized_data );
        tf_serializer.deserialize_message( &serialized_msg, tf_msg.get() );
        integrator->_setTransform( *tf_msg, "bag", message->topic_name == "/tf_static" );
      } catch ( const std::exception &e ) {
        RCLCPP_ERROR( node->get_logger(), "Failed to deserialize TF message on topic %s: %s",
                      message->topic_name.c_str(), e.what() );
      }
    } else {
      auto it = topic_to_sensor.find( message->topic_name );
      if ( it != topic_to_sensor.end() ) {
        sensor_msg_count++;
        auto cloud_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
        try {
          rclcpp::SerializedMessage serialized_msg( *message->serialized_data );
          pc_serializer.deserialize_message( &serialized_msg, cloud_msg.get() );
          cloud_queue.emplace_back( it->second, cloud_msg );
        } catch ( const std::exception &e ) {
          RCLCPP_ERROR( node->get_logger(),
                        "Failed to deserialize PointCloud2 message on topic %s: %s",
                        message->topic_name.c_str(), e.what() );
        }

        if ( sensor_msg_count % 20 == 0 || sensor_msg_count == target ) {
          double percent = target > 0 ? ( 100.0 * sensor_msg_count / target ) : 0;
          auto elapsed_s = std::chrono::duration_cast<std::chrono::seconds>( map_bag::clock::now() -
                                                                             start_wall_time )
                               .count();
          double rate = elapsed_s > 0 ? ( static_cast<double>( timings.size() ) / elapsed_s ) : 0;

          std::cout << "\rProgress: " << std::fixed << std::setprecision( 1 ) << percent << "% ("
                    << sensor_msg_count << "/" << target << "), Clouds: " << timings.size()
                    << ", Rate: " << rate << " clouds/s, Time: " << elapsed_s << "s" << std::flush;
        }
      }
    }

    // Process queue
    while ( !cloud_queue.empty() ) {
      if ( cloud_limit > 0 && timings.size() >= cloud_limit ) {
        // We reached the limit, clear the queue and we'll break the main loop next.
        cloud_queue.clear();
        break;
      }

      auto &queued = cloud_queue.front();

      // Check transform
      if ( integrator->canTransform( map_bag->frame(), queued.cloud_msg->header.frame_id,
                                     queued.cloud_msg->header.stamp ) ) {
        map_bag::PointCloud point_cloud = message_conversions::msgToPointCloud( *queued.cloud_msg );
        auto integration_start = std::chrono::high_resolution_clock::now();
        integrator->integrate( queued.config, point_cloud );
        auto integration_end = std::chrono::high_resolution_clock::now();
        double duration_ms =
            std::chrono::duration<double, std::milli>( integration_end - integration_start ).count();
        timings.push_back( duration_ms );
        cloud_queue.pop_front();
      } else {
        // If the cloud is older than the current bag message by more than some threshold, give up.
        int64_t msg_ns = message->recv_timestamp;
        int64_t cloud_ns = rclcpp::Time( queued.cloud_msg->header.stamp ).nanoseconds();
        if ( static_cast<double>( msg_ns - cloud_ns ) / 1e9 > tf_timeout_val ) {
          cloud_queue.pop_front();
          ++dropped;
        } else {
          // Wait for more TFs
          break;
        }
      }
    }
    if ( cloud_limit > 0 && timings.size() >= cloud_limit )
      break;
  }
  std::cout << std::endl;
  RCLCPP_INFO( node->get_logger(), "Finished processing bag." );
  auto end_wall_time = map_bag::clock::now();
  double total_wall_time = std::chrono::duration<double>( end_wall_time - start_wall_time ).count();

  double total_integration_time_ms = 0;
  for ( double t : timings ) total_integration_time_ms += t;
  double avg_integration_time_ms = timings.empty() ? 0 : total_integration_time_ms / timings.size();

  std::cout << "--- Statistics ---" << std::endl;
  std::cout << "Total Wall Time:         " << total_wall_time << " s" << std::endl;
  std::cout << "Total Integrations:      " << timings.size() << std::endl;
  std::cout << "Total Integration Time:  " << total_integration_time_ms / 1000.0 << " s" << std::endl;
  std::cout << "Average Integration:     " << avg_integration_time_ms << " ms" << std::endl;
  std::cout << "Dropped Clouds (tf-timeout): " << dropped << std::endl;
  std::cout << "Unresolved at EOF:       " << cloud_queue.size() << std::endl;
  std::cout << "Final Map Count:         " << map_bag->size() << std::endl;
  std::cout << "Map Memory Usage: " << map_bag->getMemoryUsage() / ( 1024.0 * 1024.0 ) << " MB"
            << std::endl;

  if ( !timings_path.empty() ) {
    std::ofstream timings_file( timings_path );
    if ( timings_file.is_open() ) {
      timings_file << "integration_index,duration_ms" << std::endl;
      for ( size_t i = 0; i < timings.size(); ++i ) {
        timings_file << i << "," << timings[i] << std::endl;
      }
      RCLCPP_INFO( node->get_logger(), "Individual timings written to %s", timings_path.c_str() );
    } else {
      RCLCPP_ERROR( node->get_logger(), "Failed to open timings file for writing: %s",
                    timings_path.c_str() );
    }
  }

  RCLCPP_INFO( node->get_logger(), "Publishing MapBag on /map_bag..." );
  MapBagPublisher publisher( *node, "/map_bag", map_bag, {} );

  RCLCPP_INFO( node->get_logger(), "Spinning node. Press Ctrl+C to exit." );
  rclcpp::spin( node );

  rclcpp::shutdown();
  return 0;
}
