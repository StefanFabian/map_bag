//
// Created by stefan on 15.05.24.
//

#ifndef MAP_BAG_RVIZ_PLUGIN__GRIDMAPDISPLAY_HPP_
#define MAP_BAG_RVIZ_PLUGIN__GRIDMAPDISPLAY_HPP_

#include <map_bag/events/map_bag_listener.hpp>
#include <map_bag_msgs/msg/map_bag.hpp>
#include <map_bag_ros/map_bag_subscriber.hpp>

#include <rviz_common/message_filter_display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/editable_enum_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>

#include <chrono>

namespace Ogre
{
class SceneNode;
}

namespace rviz_common
{
namespace properties
{
class BoolProperty;
class ColorProperty;
class FloatProperty;
class IntProperty;
class EnumProperty;
class EditableEnumProperty;
} // namespace properties
} // namespace rviz_common

namespace map_bag_rviz_plugin
{

class MapBagVisual;

class MapBagDisplay : public rviz_common::Display, public map_bag::MapBagListener
{
  Q_OBJECT

public:
  MapBagDisplay();
  ~MapBagDisplay() override;

protected:
  void onInitialize() override;

  void reset() override;
  void onEnable() override;
  void onDisable() override;

private Q_SLOTS:
  void updateAllMapVisibility();
  void updateMapVisibility();
  void updateLayerOptions();
  void updateTopic();
  void updateTopicOptions();
  void updateVisualization();

public:
#ifdef MAP_BAG_RVIZ_PLUGIN_FLOAT_UPDATE
  // Documented as seconds but rviz passes nanoseconds.
  void update( float wall_dt, float ) override
  {
    update( std::chrono::nanoseconds( static_cast<int64_t>( wall_dt ) ) );
  }
#else
  void update( std::chrono::nanoseconds wall_dt, std::chrono::nanoseconds ) override
  {
    update( wall_dt );
  }
#endif

private:
  void update( std::chrono::nanoseconds wall_dt );

  void onMapUpdated( const map_bag::MapUpdateInformation &information ) noexcept override;

  void subscribe();

  void onMapCreated( const map_bag::MapCreateInformation &information ) noexcept override;
  void onMapDeleted( const map_bag::MapDeleteInformation &information ) noexcept override;
  void onMapBagCleared() noexcept override;

  BoolProperty *createMapProperty( const map_bag::Map::ConstSharedPtr &map );

  std::shared_ptr<MapBagVisual> map_bag_visual_;
  map_bag_ros::MapBagSubscriber::SharedPtr map_bag_subscriber_;

  // Property variables
  rviz_common::properties::EditableEnumProperty *topic_property_;
  rviz_common::properties::FloatProperty *alpha_property_;
  rviz_common::properties::BoolProperty *show_grid_lines_property_;
  rviz_common::properties::ColorProperty *grid_color_property_;
  rviz_common::properties::EnumProperty *mesh_mode_property_;
  rviz_common::properties::EnumProperty *tile_connection_mode_property_;
  rviz_common::properties::EnumProperty *height_mode_property_;
  rviz_common::properties::EnumProperty *height_layer_property_;
  rviz_common::properties::BoolProperty *use_height_limit_property_;
  rviz_common::properties::FloatProperty *height_limit_property_;
  rviz_common::properties::EnumProperty *color_mode_property_;
  rviz_common::properties::EnumProperty *color_layer_property_;
  rviz_common::properties::ColorProperty *flat_color_property_;
  rviz_common::properties::EnumProperty *gradient_method_property_;
  rviz_common::properties::BoolProperty *autocompute_intensity_bounds_property_;
  rviz_common::properties::FloatProperty *min_intensity_property_;
  rviz_common::properties::FloatProperty *max_intensity_property_;
  rviz_common::properties::BoolProperty *show_map_planes_property_;
  rviz_common::properties::ColorProperty *map_plane_color_property_;
  rviz_common::properties::FloatProperty *map_plane_alpha_property_;
  rviz_common::properties::FloatProperty *map_plane_grid_cell_size_property_;
  rviz_common::properties::BoolProperty *maps_property_;
  std::unordered_map<std::string, rviz_common::properties::BoolProperty *> map_properties_;

  //! Whether the visual has been initialized for the current subscription.
  bool initialized_visual_ = false;
  std::chrono::nanoseconds time_to_next_status_update_ = {};
};

} // namespace map_bag_rviz_plugin
#endif // MAP_BAG_RVIZ_PLUGIN__GRIDMAPDISPLAY_HPP_
