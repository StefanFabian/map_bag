//
// Created by Stefan Fabian on 28.12.20.
//

#ifndef MAP_BAG_ROS_INTEGRATORS_TF2_HEIGHTMAP_INTEGRATOR_H
#define MAP_BAG_ROS_INTEGRATORS_TF2_HEIGHTMAP_INTEGRATOR_H

#include <map_bag/integrators/heightmap_integrator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace map_bag_ros
{
namespace integrators
{

using IntegratorMode = map_bag::integrators::HeightmapIntegrator::IntegratorMode;

using map_bag::integrators::HeightmapIntegratorSettings;

class Tf2HeightmapIntegrator : public map_bag::integrators::HeightmapIntegrator
{
public:
  MAP_BAG_PTR_DEFINITIONS( Tf2HeightmapIntegrator );

  explicit Tf2HeightmapIntegrator( rclcpp::Node::SharedPtr node, map_bag::MapBag::SharedPtr map,
                                   HeightmapIntegratorSettings settings = {} )
      : HeightmapIntegrator( std::move( map ), settings ), node_( std::move( node ) ),
        tf_buffer_( node_->get_clock() ), tf_listener_( tf_buffer_, node_ )
  {
  }

  /*!
   * Integrates the given height map into the world height map this integrator is operating on.
   * If the heightmap is in a different frame, it will be translated using tf2 information.
   * @param heightmap The input height map.
   * @param mode Mode that sets which fields will be written.
   */
  void integrate( const typename map_bag::HeightmapRef::ConstSharedPtr &heightmap,
                  IntegratorMode mode = IntegratorMode::SourceKnown ) override
  {
    using namespace hector_math;
    // Get heightmap origin in map frame
    Vector3d translation = Vector3d::Zero();
    if ( !heightmap->frame().empty() && !map_->frame().empty() ) {
      try {
        geometry_msgs::msg::TransformStamped transform_msg = tf_buffer_.lookupTransform(
            map()->frame(), heightmap->frame(),
            std::chrono::time_point<map_bag::clock, std::chrono::nanoseconds>(
                heightmap->timestamp() ) );
        translation = tf2::transformToEigen( transform_msg.transform ).translation();
      } catch ( tf2::ExtrapolationException &ex ) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 10000,
            "Extrapolation error while trying to look up transform from '%s' to '%s'. Can't "
            "merge heightmap.\nError: %s",
            map_->frame().c_str(), heightmap->frame().c_str(), ex.what() );
        return;
      } catch ( tf2::LookupException &ex ) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 10000,
            "Failed to look up transform from '%s' to '%s'. Can't merge heightmap.\nError: %s",
            map_->frame().c_str(), heightmap->frame().c_str(), ex.what() );
        return;
      } catch ( tf2::ConnectivityException &ex ) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 10000,
            "Connectivity exception when trying to look up transform from '%s' to '%s'. Can't "
            "merge heightmap.\nError: %s",
            map_->frame().c_str(), heightmap->frame().c_str(), ex.what() );
        return;
      } catch ( tf2::InvalidArgumentException &ex ) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 10000,
            "Invalid argument exception while trying to look up transform from '%s' to '%s'. "
            "Can't merge heightmap.\nError: %s",
            map_->frame().c_str(), heightmap->frame().c_str(), ex.what() );
        return;
      }
    }

    HeightmapIntegrator::integrate(
        std::make_shared<map_bag::Heightmap>(
            heightmap->elevation() + static_cast<float>( translation.z() ), heightmap->resolution(),
            heightmap->origin2D() + translation.head<2>(), map_->frame(), heightmap->timestamp() ),
        mode );
  }

private:
  rclcpp::Node::SharedPtr node_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};
} // namespace integrators
} // namespace map_bag_ros

#endif // MAP_BAG_ROS_INTEGRATORS_TF2_HEIGHTMAP_INTEGRATOR_H
