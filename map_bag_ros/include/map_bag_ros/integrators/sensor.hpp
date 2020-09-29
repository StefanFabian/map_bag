//
// Created by stefan on 21.02.25.
//

#ifndef MAP_BAG_ROS_SENSOR_HPP
#define MAP_BAG_ROS_SENSOR_HPP

#include <map_bag/integrators/sensor.hpp>

namespace map_bag_ros::integrators
{

struct Sensor : public map_bag::integrators::Sensor {
  std::string topic;
};

} // namespace map_bag_ros::integrators

#endif // MAP_BAG_ROS_SENSOR_HPP
