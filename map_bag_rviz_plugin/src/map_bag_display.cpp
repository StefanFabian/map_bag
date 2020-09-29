//
// Created by stefan on 15.05.24.
//

#include "map_bag_rviz_plugin/map_bag_display.hpp"
#include "map_bag_rviz_plugin/map_bag_visual.hpp"

#include <OgreSceneManager.h>
#include <OgreSceneNode.h>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/editable_combo_box.hpp>
#include <rviz_common/properties/editable_enum_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/vector_property.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <QSignalBlocker>
#include <string>
#include <vector>

using namespace rviz_common::properties;

namespace map_bag_rviz_plugin
{
MapBagDisplay::MapBagDisplay() : MapBagListener( nullptr )
{
  topic_property_ = new EditableEnumProperty(
      "Topic",
      "/map_bag", "Map Bag namespace to subscribe to. If you have a topic named /map_bag/update, /map_bag is the namespace.",
      this, SLOT( updateTopic() ) );
  connect( topic_property_, &EditableEnumProperty::requestOptions, this,
           &MapBagDisplay::updateTopicOptions, Qt::DirectConnection );
  alpha_property_ = new FloatProperty( "Alpha", 1.0, "0 is fully transparent, 1.0 is fully opaque.",
                                       this, SLOT( updateVisualization() ) );

  show_grid_lines_property_ = new BoolProperty(
      "Show Grid Lines", true, "Whether to show the lines connecting the grid cells.", this,
      SLOT( updateVisualization() ) );

  grid_color_property_ =
      new ColorProperty( "Grid Color", QColor( 0, 0, 0 ), "Color to draw the grid.", this,
                         SLOT( updateVisualization() ) );
  grid_color_property_->hide();

  mesh_mode_property_ =
      new EnumProperty( "Mesh Mode", "Mesh",
                        "Select the mesh construction mode. Mesh connects cell center points. "
                        "Tiles renders each cell as a small square.",
                        this, SLOT( updateVisualization() ) );
  mesh_mode_property_->addOption( "Mesh", int( MapVisual::MeshMode::Mesh ) );
  mesh_mode_property_->addOption( "Tiles", int( MapVisual::MeshMode::Tiles ) );

  tile_connection_mode_property_ =
      new EnumProperty( "Tile Connections", "Full",
                        "How tiles connect to neighbors. None: isolated tiles only. "
                        "Direct: connect to 4 direct neighbors. Full: connect to all 8 neighbors.",
                        this, SLOT( updateVisualization() ) );
  tile_connection_mode_property_->addOption( "None", int( MapVisual::TileConnectionMode::None ) );
  tile_connection_mode_property_->addOption( "Direct", int( MapVisual::TileConnectionMode::Direct ) );
  tile_connection_mode_property_->addOption( "Full", int( MapVisual::TileConnectionMode::Full ) );
  tile_connection_mode_property_->hide();

  height_mode_property_ = new EnumProperty( "Height Transformer", "Layer",
                                            "Select the transformer to use to set the height.",
                                            this, SLOT( updateVisualization() ) );
  height_mode_property_->addOption( "Flat", int( MapVisual::HeightTransformer::Flat ) );
  height_mode_property_->addOption( "Layer", int( MapVisual::HeightTransformer::Layer ) );
  height_mode_property_->addOption( "Plane", int( MapVisual::HeightTransformer::Plane ) );

  height_layer_property_ =
      new EnumProperty( "Height Layer", "elevation", "Select the map layer to compute the height.",
                        this, SLOT( updateVisualization() ) );
  connect( height_layer_property_, &EnumProperty::requestOptions, this,
           &MapBagDisplay::updateLayerOptions, Qt::DirectConnection );

  use_height_limit_property_ = new BoolProperty(
      "Limit Height", false,
      "Clamp elevations to a maximum height above each map's plane. Useful while driving to "
      "flatten overhangs and tall obstacles. Does not remove separate maps above this one - "
      "use the Maps tree for that.",
      this, SLOT( updateVisualization() ) );
  height_limit_property_ = new FloatProperty( "Max Height Above Plane", 1.0f,
                                              "Maximum height above the map plane in meters.", this,
                                              SLOT( updateVisualization() ) );
  height_limit_property_->setMin( 0.0f );
  height_limit_property_->hide();

  color_mode_property_ = new EnumProperty( "Color Transformer", "Intensity",
                                           "Select the transformer to use to set the color.", this,
                                           SLOT( updateVisualization() ) );
  color_mode_property_->addOption( "FlatColor", int( MapVisual::ColorMode::Flat ) );
  color_mode_property_->addOption( "Color", int( MapVisual::ColorMode::Color ) );
  color_mode_property_->addOption( "Intensity", int( MapVisual::ColorMode::Intensity ) );

  flat_color_property_ =
      new ColorProperty( "Color", QColor( 255, 255, 255 ), "Color to draw the mesh.", this,
                         SLOT( updateVisualization() ) );
  flat_color_property_->hide();

  color_layer_property_ =
      new EnumProperty( "Color Layer", "elevation", "Select the map layer to compute the color.",
                        this, SLOT( updateVisualization() ) );
  connect( color_layer_property_, &EnumProperty::requestOptions, this,
           &MapBagDisplay::updateLayerOptions, Qt::DirectConnection );

  gradient_method_property_ = new EnumProperty(
      "Color Gradient", "Turbo", "Gradient method to use to convert intensity values to colors.",
      this, SLOT( updateVisualization() ) );
  gradient_method_property_->addOption( "Turbo", int( hector_math::coloring::GradientMethod::Turbo ) );
  gradient_method_property_->addOption( "Civides",
                                        int( hector_math::coloring::GradientMethod::Civides ) );
  gradient_method_property_->addOption( "Blue2Red",
                                        int( hector_math::coloring::GradientMethod::Blue2Red ) );
  gradient_method_property_->addOption( "Red2Blue",
                                        int( hector_math::coloring::GradientMethod::Red2Blue ) );
  gradient_method_property_->addOption( "Grayscale",
                                        int( hector_math::coloring::GradientMethod::Grayscale ) );

  autocompute_intensity_bounds_property_ = new BoolProperty(
      "Autocompute Intensity Bounds", true, "Compute the intensity min/max values automatically.",
      this, SLOT( updateVisualization() ) );

  min_intensity_property_ = new FloatProperty(
      "Min Intensity", -1.0,
      "Minimum possible intensity value, used to interpolate from Min Color to Max Color.", this,
      SLOT( updateVisualization() ) );
  min_intensity_property_->setReadOnly( true );

  max_intensity_property_ = new FloatProperty(
      "Max Intensity", 3.0,
      "Maximum possible intensity value, used to interpolate from Min Color to Max Color.", this,
      SLOT( updateVisualization() ) );
  max_intensity_property_->setReadOnly( true );

  show_map_planes_property_ = new BoolProperty( "Show Map Planes", false, "Show the map planes",
                                                this, SLOT( updateVisualization() ) );

  map_plane_color_property_ =
      new ColorProperty( "Map Plane Color", QColor( 255, 0, 0 ), "Color to fill the map planes.",
                         this, SLOT( updateVisualization() ) );
  map_plane_color_property_->hide();
  map_plane_alpha_property_ =
      new FloatProperty( "Map Plane Alpha", 0.25, "Alpha value for the map planes.", this,
                         SLOT( updateVisualization() ) );
  map_plane_alpha_property_->hide();
  map_plane_grid_cell_size_property_ = new FloatProperty(
      "Map Plane Grid Cell Size", 1.0, "Size of grid cells on the map plane in meters.", this,
      SLOT( updateVisualization() ) );
  map_plane_grid_cell_size_property_->hide();

  maps_property_ =
      new BoolProperty( "Maps", true, "Show/Hide submaps", this, SLOT( updateAllMapVisibility() ) );
}

MapBagDisplay::~MapBagDisplay() = default;

void MapBagDisplay::onInitialize()
{
  if ( isEnabled() )
    subscribe();
}

void MapBagDisplay::onEnable()
{
  if ( map_bag_visual_ )
    map_bag_visual_->setVisible( true );
  subscribe();
}

void MapBagDisplay::onDisable()
{
  if ( map_bag_visual_ )
    map_bag_visual_->setVisible( false );
  map_bag_subscriber_.reset();
}

void MapBagDisplay::reset()
{
  map_bag_visual_.reset();
  map_bag_subscriber_.reset();
  maps_property_->removeChildren();
  map_properties_.clear();
  if ( isEnabled() )
    subscribe();
}

void MapBagDisplay::updateAllMapVisibility()
{
  for ( const auto &[_, prop] : map_properties_ ) { prop->setBool( maps_property_->getBool() ); }
}

void MapBagDisplay::updateMapVisibility()
{
  for ( const auto &[id, prop] : map_properties_ ) {
    map_bag_visual_->setMapVisible( id, prop->getBool() );
  }
}

void MapBagDisplay::updateLayerOptions()
{
  if ( !map_bag_subscriber_ )
    return;
  const auto map = map_bag_subscriber_->map();
  if ( !map )
    return;
  color_layer_property_->clearOptions();
  height_layer_property_->clearOptions();
  if ( map->getLayerNames().empty() ) {
    color_layer_property_->addOptionStd( "elevation" );
    height_layer_property_->addOptionStd( "elevation" );
    return;
  }
  for ( const auto &layer : map->getLayerNames() ) {
    color_layer_property_->addOptionStd( layer );
    height_layer_property_->addOptionStd( layer );
  }
  color_layer_property_->sortOptions();
  height_layer_property_->sortOptions();
}

void MapBagDisplay::updateTopic() { reset(); }

void MapBagDisplay::updateTopicOptions()
{
  const auto node_abstraction = this->context_->getRosNodeAbstraction().lock();
  if ( !node_abstraction )
    return;
  topic_property_->clearOptions();
  auto node = node_abstraction->get_raw_node();
  std::set<std::string, std::less<>> candidates;
  for ( const auto &[name, types] : node->get_service_names_and_types() ) {
    if ( std::find( types.begin(), types.end(), "map_bag_msgs/srv/GetMapBag" ) == types.end() )
      continue;
    candidates.insert( name.substr( 0, name.length() - strlen( "/get_map_bag" ) ) );
  }
  for ( const auto &[name, types] : node->get_topic_names_and_types() ) {
    if ( std::find( types.begin(), types.end(), "map_bag_msgs/msg/MapBagUpdate" ) == types.end() )
      continue;
    auto ns = name.substr( 0, name.length() - strlen( "/update" ) );
    auto it = candidates.find( ns );
    if ( it == candidates.end() )
      continue;
    topic_property_->addOptionStd( *it );
  }
  topic_property_->sortOptions();
}

void MapBagDisplay::updateVisualization()
{
  auto mesh_mode = MapVisual::MeshMode( mesh_mode_property_->getOptionInt() );
  tile_connection_mode_property_->setHidden( mesh_mode != MapVisual::MeshMode::Tiles );

  grid_color_property_->setHidden( !show_grid_lines_property_->getBool() );
  bool autocompute_intensity = autocompute_intensity_bounds_property_->getBool();
  // While autocomputing, the properties display the computed bounds and cannot be edited.
  min_intensity_property_->setReadOnly( autocompute_intensity );
  max_intensity_property_->setReadOnly( autocompute_intensity );

  auto height_transformer = MapVisual::HeightTransformer( height_mode_property_->getOptionInt() );
  height_layer_property_->setHidden( height_transformer != MapVisual::HeightTransformer::Layer );
  const bool limit_applicable = height_transformer == MapVisual::HeightTransformer::Layer;
  use_height_limit_property_->setHidden( !limit_applicable );
  height_limit_property_->setHidden( !limit_applicable || !use_height_limit_property_->getBool() );

  auto color_mode = MapVisual::ColorMode( color_mode_property_->getOptionInt() );
  flat_color_property_->setHidden( color_mode != MapVisual::ColorMode::Flat );
  gradient_method_property_->setHidden( color_mode != MapVisual::ColorMode::Intensity );

  bool show_map_planes = show_map_planes_property_->getBool();
  map_plane_color_property_->setHidden( !show_map_planes );
  map_plane_alpha_property_->setHidden( !show_map_planes );
  map_plane_grid_cell_size_property_->setHidden( !show_map_planes );

  if ( map_bag_visual_ == nullptr || map_bag_subscriber_ == nullptr )
    return;
  // Update color and height layer and make sure they have a value (fallback to first option otherwise)
  // The value does not have to be valid, as the visual will handle that, but if empty we might as well set it to something
  const auto &map = map_bag_subscriber_->map();
  std::string color_layer = color_layer_property_->getStdString();
  std::string height_layer = height_layer_property_->getStdString();
  if ( map != nullptr && !map->getLayerNames().empty() ) {
    if ( height_layer.empty() ) {
      height_layer = map->getLayerNames().front();
      height_layer_property_->setStdString( height_layer );
    }
    if ( color_layer.empty() ) {
      color_layer = height_layer;
      color_layer_property_->setStdString( color_layer );
    }
  }
  map_bag_visual_->setHeightLayer( height_layer );
  map_bag_visual_->setColorLayer( color_layer );

  map_bag_visual_->setAlpha( alpha_property_->getFloat() );
  map_bag_visual_->setColorGradientMethod(
      hector_math::coloring::GradientMethod( gradient_method_property_->getOptionInt() ) );
  map_bag_visual_->setColorMode( color_mode );
  map_bag_visual_->setFlatColor( flat_color_property_->getOgreColor() );
  map_bag_visual_->setGridColor( grid_color_property_->getOgreColor() );
  map_bag_visual_->setHeightTransformer( height_transformer );
  const bool height_limit_enabled = use_height_limit_property_->getBool() && limit_applicable;
  map_bag_visual_->setHeightLimit( height_limit_enabled ? height_limit_property_->getFloat()
                                                        : MapVisual::NO_HEIGHT_LIMIT );
  map_bag_visual_->setShowMapPlanes( show_map_planes );
  Ogre::ColourValue map_plane_color = map_plane_color_property_->getOgreColor();
  map_plane_color.a = map_plane_alpha_property_->getFloat();
  map_bag_visual_->setMapPlaneColor( map_plane_color );
  map_bag_visual_->setMeshMode( mesh_mode );
  map_bag_visual_->setTileConnectionMode(
      MapVisual::TileConnectionMode( tile_connection_mode_property_->getOptionInt() ) );
  map_bag_visual_->setShowGridLines( show_grid_lines_property_->getBool() );
  map_bag_visual_->setShowMapPlanes( show_map_planes_property_->getBool() );
  float plane_grid_cell_size = map_plane_grid_cell_size_property_->getFloat();
  if ( plane_grid_cell_size < 0.01f ) {
    map_plane_grid_cell_size_property_->setFloat( 0.01f );
    plane_grid_cell_size = 0.01f;
  }
  map_bag_visual_->setMapPlaneGridCellSize( plane_grid_cell_size );
  map_bag_visual_->setAutocomputeIntensityBounds( autocompute_intensity );
  if ( !autocompute_intensity ) {
    map_bag_visual_->setIntensityBounds(
        { min_intensity_property_->getFloat(), max_intensity_property_->getFloat() } );
  }
}

void MapBagDisplay::update( std::chrono::nanoseconds wall_dt )
{
  using namespace std::chrono_literals;
  if ( map_bag_subscriber_ == nullptr )
    return;
  if ( !map_bag_subscriber_->map() ) {
    setStatus( StatusLevel::Warn, "Topic", "Waiting for initial map" );
    return;
  }
  if ( map_bag_subscriber_->status() == map_bag_ros::MapBagSubscriber::OK ) {
    setStatus( StatusLevel::Ok, "Topic", "OK" );
  } else if ( map_bag_subscriber_->status() == map_bag_ros::MapBagSubscriber::LOADING ) {
    setStatus( StatusLevel::Warn, "Topic", "Loading map" );
  } else if ( map_bag_subscriber_->status() == map_bag_ros::MapBagSubscriber::RELOADING ) {
    setStatus( StatusLevel::Warn, "Topic", "Reloading map" );
  }
  if ( !initialized_visual_ ) {
    initialized_visual_ = true;
    maps_property_->removeChildren();
    map_properties_.clear();
    map_bag_visual_ =
        std::make_shared<MapBagVisual>( map_bag_subscriber_->map(), scene_manager_, scene_node_ );
    map_bag::MapBagListener::subscribe( map_bag_subscriber_->map() );
    maps_property_->setName( QString( "%1 Maps" ).arg( map_bag_subscriber_->map()->size() ) );
    for ( const auto &[_, map] : *map_bag_subscriber_->map() ) {
      auto *map_prop = createMapProperty( map );
      maps_property_->addChild( map_prop );
      map_properties_.try_emplace( map->id(), map_prop );
    }
    updateVisualization();
  }

  {
    auto lock = map_bag_subscriber_->map()->lockForRead();
    map_bag_visual_->update();
  }

  if ( autocompute_intensity_bounds_property_->getBool() ) {
    const IntensityBounds &bounds = map_bag_visual_->intensityBounds();
    if ( map_bag::IsKnownValue( bounds.min ) && map_bag::IsKnownValue( bounds.max ) ) {
      const QSignalBlocker min_blocker( min_intensity_property_ );
      const QSignalBlocker max_blocker( max_intensity_property_ );
      min_intensity_property_->setFloat( bounds.min );
      max_intensity_property_->setFloat( bounds.max );
    }
  }

  time_to_next_status_update_ -= wall_dt;
  if ( time_to_next_status_update_.count() > 0 )
    return;

  time_to_next_status_update_ = 1s;
  const auto timestamp = map_bag_subscriber_->map()->timestamp();
  if ( timestamp.time_since_epoch().count() == 0 ) {
    setStatus( StatusProperty::Warn, "Last Update", "No timestamp available" );
    return;
  }
  const auto diff =
      std::chrono::duration_cast<std::chrono::seconds>( map_bag::clock::now() - timestamp );
  StatusLevel level = diff.count() > 10 ? StatusProperty::Warn : StatusProperty::Ok;
  setStatus( level, "Last Update", QString( "%1s ago" ).arg( diff.count() ) );
}

void MapBagDisplay::subscribe()
{
  if ( map_bag_subscriber_ )
    return; // Already subscribed
  if ( topic_property_->getStdString().empty() ) {
    setStatus( StatusLevel::Error, "Topic", "No topic selected." );
    return;
  }
  const auto node_abstraction = this->context_->getRosNodeAbstraction().lock();
  if ( !node_abstraction ) {
    setStatus( StatusLevel::Error, "Topic", "No ROS node available." );
    return;
  }
  map_bag_subscriber_ = std::make_shared<map_bag_ros::MapBagSubscriber>(
      *node_abstraction->get_raw_node(), topic_property_->getStdString() );
  setStatus( StatusLevel::Warn, "Topic", "Waiting for subscription to finish." );
  initialized_visual_ = false; // Reset visual initialization state
}

void MapBagDisplay::onMapCreated( const map_bag::MapCreateInformation &information ) noexcept
{
  maps_property_->setName( QString( "%1 Maps" ).arg( map_bag_subscriber_->map()->size() ) );
  auto *prop = createMapProperty( information.map );
  maps_property_->addChild( prop );
  map_properties_.try_emplace( information.map->id(), prop );
}

void MapBagDisplay::onMapDeleted( const map_bag::MapDeleteInformation &information ) noexcept
{
  maps_property_->setName( QString( "%1 Maps" ).arg( map_bag_subscriber_->map()->size() ) );
  auto it = map_properties_.find( information.map->id() );
  if ( it == map_properties_.end() )
    return;
  BoolProperty *prop = it->second;
  map_properties_.erase( it );
  delete prop;
}

void MapBagDisplay::onMapBagCleared() noexcept
{
  maps_property_->removeChildren();
  map_properties_.clear();
}

BoolProperty *MapBagDisplay::createMapProperty( const map_bag::Map::ConstSharedPtr &map )
{
  std::stringstream name;
  // Output origin x, y, z with one decimal
  name << std::fixed << std::setprecision( 1 ) << map->origin().x() << "; " << map->origin().y()
       << "; " << map->origin().z() << " - ID: " << map->id();

  auto *prop = new BoolProperty( QString::fromStdString( name.str() ), true, "Show map", nullptr,
                                 SLOT( updateMapVisibility() ), this );
  auto *origin = new VectorProperty( "Origin", Ogre::Vector3::ZERO, "Map origin", prop );
  origin->setReadOnly( true );
  origin->setVector( Ogre::Vector3( map->origin().x(), map->origin().y(), map->origin().z() ) );
  auto *size = new VectorProperty( "Size", Ogre::Vector3::ZERO, "Map size", prop );
  size->setReadOnly( true );
  Eigen::AlignedBox3d bb = map->boundingBox();
  size->setVector( Ogre::Vector3( bb.sizes().x(), bb.sizes().y(), bb.sizes().z() ) );
  auto *gradient_x = new FloatProperty( "Gradient X", 0.0, "Gradient in x direction", prop );
  gradient_x->setReadOnly( true );
  gradient_x->setFloat( map->gradientX() );
  auto *gradient_y = new FloatProperty( "Gradient Y", 0.0, "Gradient in y direction", prop );
  gradient_y->setReadOnly( true );
  gradient_y->setFloat( map->gradientY() );
  return prop;
}

void MapBagDisplay::onMapUpdated( const map_bag::MapUpdateInformation &information ) noexcept
{
  auto it = map_properties_.find( information.map->id() );
  if ( it == map_properties_.end() )
    return;
  BoolProperty *prop = it->second;
  auto *origin = dynamic_cast<VectorProperty *>( prop->childAt( 0 ) );
  origin->setVector( Ogre::Vector3( information.map->origin().x(), information.map->origin().y(),
                                    information.map->origin().z() ) );
}

} // end namespace map_bag_rviz_plugin

PLUGINLIB_EXPORT_CLASS( map_bag_rviz_plugin::MapBagDisplay, rviz_common::Display )
