
#ifndef MAP_BAG_RVIZ_PLUGIN_MAP_BAG_VISUAL_HPP
#define MAP_BAG_RVIZ_PLUGIN_MAP_BAG_VISUAL_HPP

#include "map_visual.hpp"

#ifndef Q_MOC_RUN

#include <OgreMaterial.h>
#include <OgreSharedPtr.h>

#endif // Q_MOC_RUN

#include <map_bag/events/map_bag_listener.hpp>
#include <map_bag_msgs/msg/map_bag.hpp>
#include <mutex>
#include <string>
#include <variant>
#include <vector>

namespace map_bag_rviz_plugin
{

class MapBagVisual : public map_bag::MapBagListener
{
public:
  MapBagVisual( map_bag::MapBag::SharedPtr map_bag, Ogre::SceneManager *sceneManager,
                Ogre::SceneNode *parentNode );
  ~MapBagVisual() override;

  // Set the coordinate frame pose.
  void setFramePosition( const Ogre::Vector3 &position );
  void setFrameOrientation( const Ogre::Quaternion &orientation );

  void setAlpha( float value );
  void setColorGradientMethod( hector_math::coloring::GradientMethod method );
  void setColorLayer( const std::string &layer );
  void setColorMode( MapVisual::ColorMode color_mode );
  void setFlatColor( const Ogre::ColourValue &color );
  void setGridColor( const Ogre::ColourValue &color );
  void setHeightLayer( const std::string &layer );
  //! Clamp elevations to at most this many meters above each map's plane.
  //! MapVisual::NO_HEIGHT_LIMIT disables the limit.
  void setHeightLimit( float value );
  void setHeightTransformer( MapVisual::HeightTransformer height_transformer );
  //! If true, the intensity bounds are computed from the data of all maps' color layers.
  void setAutocomputeIntensityBounds( bool value );
  //! Set the bounds used to map intensity values to gradient colors.
  //! Only used if autocompute is disabled.
  void setIntensityBounds( const IntensityBounds &bounds );

  //! The currently effective intensity bounds (computed or manually set).
  const IntensityBounds &intensityBounds() const { return intensity_bounds_; }

  void setMeshMode( MapVisual::MeshMode mode );
  void setTileConnectionMode( MapVisual::TileConnectionMode mode );
  void setMapPlaneColor( const Ogre::ColourValue &color );
  void setMapPlaneGridCellSize( float value );
  void setMapVisible( const std::string &id, bool visible );
  void setVisible( bool value );
  void setShowGridLines( bool value );
  void setShowMapPlanes( bool visible );

  void update();

protected:
  void onMapCreated( const map_bag::MapCreateInformation &information ) noexcept override;
  void onMapUpdated( const map_bag::MapUpdateInformation &information ) noexcept override;
  void onMapDeleted( const map_bag::MapDeleteInformation &information ) noexcept override;
  void onMapBagCleared() noexcept override;

private:
  std::unique_ptr<MapVisual> createMapVisual( const map_bag::Map::ConstSharedPtr &map );

  //! Cleared event carries no payload; std::monostate marks it in the pending queue.
  using PendingMapEvent = std::variant<map_bag::MapCreateInformation, map_bag::MapUpdateInformation,
                                       map_bag::MapDeleteInformation, std::monostate>;
  //! Apply a queued event on the main thread. One overload per event kind.
  void applyEvent( const map_bag::MapCreateInformation &information );
  void applyEvent( const map_bag::MapUpdateInformation &information );
  void applyEvent( const map_bag::MapDeleteInformation &information );
  void applyEvent( std::monostate cleared );

  Ogre::SceneNode *root_node_;
  Ogre::SceneManager *scene_manager_;

  std::unordered_map<map_bag::Map::ConstSharedPtr, std::unique_ptr<MapVisual>> map_visuals_;

  //! Listener callbacks fire on the integration thread; they only enqueue here. All scene/visual
  //! mutation happens on the main thread when update() drains the queue.
  std::mutex pending_events_mutex_;
  std::vector<PendingMapEvent> pending_events_;

  Ogre::MaterialPtr mesh_material_;
  Ogre::MaterialPtr map_plane_material_;
  Ogre::MaterialPtr grid_material_;

  Ogre::ColourValue flat_color_;
  Ogre::ColourValue map_plane_color_;
  float alpha_ = 1;
  bool show_grid_lines_ = true;
  std::string height_layer_ = "elevation";
  MapVisual::HeightTransformer height_transformer_ = MapVisual::HeightTransformer::Layer;
  float height_limit_ = MapVisual::NO_HEIGHT_LIMIT;
  MapVisual::MeshMode mesh_mode_ = MapVisual::MeshMode::Mesh;
  MapVisual::TileConnectionMode tile_connection_mode_ = MapVisual::TileConnectionMode::Full;
  std::string color_layer_ = "elevation";
  MapVisual::ColorMode color_mode_ = MapVisual::ColorMode::Intensity;
  hector_math::coloring::GradientMethod gradient_method_ =
      hector_math::coloring::DEFAULT_GRADIENT_METHOD;
  IntensityBounds intensity_bounds_;
  float map_plane_grid_cell_size_ = 1.0f;
  bool autocompute_intensity_bounds_ = true;
  bool show_map_planes_ = false;
  bool is_dirty_ = true;
};

} // namespace map_bag_rviz_plugin
#endif // MAP_BAG_RVIZ_PLUGIN_MAP_BAG_VISUAL_HPP
