//
// Created by Stefan Fabian on 18.10.23.
//

#include "mapper.hpp"

#include "map_bag_ros/integrators/wavefront_debug_logger.hpp"
#include "map_bag_ros/message_conversions/map.hpp"
#include "map_bag_ros/message_conversions/point_cloud.hpp"
#include "timer.hpp"
#include <fstream>
#include <hector_math/helpers/coloring.h>
#include <map_bag/io.hpp>

using namespace map_bag_ros::integrators;
using namespace map_bag::integrators;

namespace map_bag_ros
{

Mapper::Mapper( rclcpp::Node::SharedPtr node, std::vector<map_bag_ros::integrators::Sensor> sensors,
                double resolution, const std::string &map_frame,
                const map_bag::integrators::wavefront::WavefrontIntegratorSettings &settings )
    : node_( std::move( node ) ), sensors_( std::move( sensors ) )
{
  RCLCPP_INFO( node_->get_logger(), "Initializing mapper in frame %s with resolution %f",
               map_frame.c_str(), resolution );
  if ( settings.force_single_map ) {
    RCLCPP_INFO( node_->get_logger(), "Forcing single map." );
  }
  for ( const auto &sensor : sensors_ ) {
    if ( isPointCloudSensor( sensor.type ) ) {
      pointcloud_subs_.push_back( node_->create_subscription<sensor_msgs::msg::PointCloud2>(
          sensor.topic, rclcpp::SensorDataQoS(),
          [this, sensor]( const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg ) {
            onPointcloudMessage( sensor, msg );
          } ) );
    }
  }
  save_map_bag_srv_ = node_->create_service<map_bag_msgs::srv::SaveMapBag>(
      "save_map_bag", [this]( const map_bag_msgs::srv::SaveMapBag::Request::SharedPtr request,
                              map_bag_msgs::srv::SaveMapBag::Response::SharedPtr response ) {
        std::ofstream file( request->file_path, std::ios::binary );
        if ( !file.is_open() ) {
          response->success = false;
          response->error_message = "Could not open file for writing.";
          return;
        }
        try {
          map_bag::io::writeToStream( *map_, file );
          response->success = true;
        } catch ( const std::exception &e ) {
          response->success = false;
          response->error_message = e.what();
        }
        file.close();
      } );

  reset_srv_ = node_->create_service<std_srvs::srv::Trigger>(
      "~/reset", [this]( const std_srvs::srv::Trigger::Request::SharedPtr /*request*/,
                         std_srvs::srv::Trigger::Response::SharedPtr response ) {
        RCLCPP_INFO( node_->get_logger(), "Resetting map bag." );
        integrator_->reset();
        response->success = true;
      } );

  map_ = std::make_shared<map_bag::MapBag>( resolution, map_frame );

  integrator_ = std::make_shared<integrators::Tf2WavefrontIntegrator>( node_, map_, settings );
  if ( settings.enable_debug ) {
    integrator_->setDebugLogger( std::make_shared<integrators::WavefrontRosDebugLogger>(
        node_, map_->resolution(), map_->frame() ) );
  }

  // Maximum rate at which map updates are published to subscribers. The default keeps
  // bandwidth low on the robot; evaluations that measure map latency raise it.
  const double max_update_rate = node_->declare_parameter(
      "map_bag_publisher.max_update_rate", map_bag_ros::MapBagPublisher::DEFAULT_MAX_UPDATE_RATE );
  map_bag_publisher_ = std::make_shared<map_bag_ros::MapBagPublisher>(
      *node_, "map_bag", map_, std::set<std::string>{}, message_conversions::CompressionSettings{},
      max_update_rate );

  RCLCPP_INFO( node_->get_logger(), "Mapper initialized!" );
}

void Mapper::onPointcloudMessage( const integrators::Sensor &sensor,
                                  const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud )
{
  RCLCPP_DEBUG( node_->get_logger(), "Integrating pointcloud from sensor %s", sensor.topic.c_str() );
  static hector_timeit::Timer timer( "Mapping", hector_timeit::Timer::Default, false, true );
  hector_timeit::TimeBlock block( timer );
  map_bag::PointCloud point_cloud = message_conversions::msgToPointCloud( *cloud );
  integrator_->integrate( sensor, point_cloud );
}
} // namespace map_bag_ros
