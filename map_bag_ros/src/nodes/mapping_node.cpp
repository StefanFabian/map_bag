//
// Created by Stefan Fabian on 18.10.23.
//

#include "../mapper.hpp"
#include "map_bag_ros/integrators/config.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <yaml-cpp/yaml.h>

namespace map_bag_ros
{

//! Builds and runs the map_bag mapper. Usable standalone (generated executable) or as a composable
//! node loaded into a container.
class MappingNode : public rclcpp::Node
{
public:
  explicit MappingNode( const rclcpp::NodeOptions &options )
      : rclcpp::Node( "mapping_node", rclcpp::NodeOptions( options ).enable_logger_service( true ) )
  {
    rcl_interfaces::msg::ParameterDescriptor config_descriptor;
    config_descriptor.description = "Path to yaml configuration file.";
    config_descriptor.read_only = true;
    declare_parameter<std::string>( "config", "", config_descriptor );

    // Mapper needs a shared_ptr to this node, which is not available during construction. Defer the
    // setup to a one-shot timer so shared_from_this() is valid.
    init_timer_ = create_wall_timer( std::chrono::milliseconds( 0 ), [this]() {
      init_timer_->cancel();
      initialize();
    } );
  }

private:
  void initialize()
  {
    const auto config_path = get_parameter( "config" ).as_string();
    if ( config_path.empty() ) {
      RCLCPP_FATAL( get_logger(), "No config file provided!" );
      return;
    }

    YAML::Node config;
    try {
      config = YAML::LoadFile( config_path );
    } catch ( const YAML::Exception &e ) {
      RCLCPP_FATAL( get_logger(), "Failed to load config file '%s': %s", config_path.c_str(),
                    e.what() );
      return;
    }

    const auto resolution = config["resolution"].as<double>( 0.05 );
    const auto map_frame = config["map_frame"].as<std::string>( "map" );
    std::vector<map_bag_ros::integrators::Sensor> sensors;
    for ( const auto &entry : config["sensors"] ) {
      const auto &name = entry.first.as<std::string>();
      const auto &sensor = entry.second;
      map_bag_ros::integrators::Sensor s;
      s.name = name;
      try {
        map_bag_ros::integrators::loadSensor( sensor, s );
        RCLCPP_INFO( get_logger(), "Configured sensor '%s' of type '%s' on topic '%s'",
                     name.c_str(), sensor["type"].as<std::string>().c_str(), s.topic.c_str() );
      } catch ( YAML::Exception &e ) {
        RCLCPP_FATAL( get_logger(), "Failed to parse sensor '%s': %s", name.c_str(), e.what() );
        return;
      }
      sensors.push_back( s );
    }

    map_bag::integrators::wavefront::WavefrontIntegratorSettings settings = {};
    map_bag_ros::integrators::loadWavefrontIntegratorSettings( config, settings );

    mapper_ =
        std::make_unique<Mapper>( shared_from_this(), sensors, resolution, map_frame, settings );
  }

  rclcpp::TimerBase::SharedPtr init_timer_;
  std::unique_ptr<Mapper> mapper_;
};

} // namespace map_bag_ros

RCLCPP_COMPONENTS_REGISTER_NODE( map_bag_ros::MappingNode )
