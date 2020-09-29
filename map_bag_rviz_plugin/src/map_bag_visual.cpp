
#include "map_bag_rviz_plugin/map_bag_visual.hpp"

#include "./timer.hpp"

#include <Ogre.h>
#include <OgreMaterialManager.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>
#include <OgreTechnique.h>
#include <OgreTextureManager.h>

#include <rclcpp/rclcpp.hpp>

#include <hector_math/helpers/coloring.h>
#include <string>
#include <vector>

using namespace map_bag;

namespace map_bag_rviz_plugin
{

MapBagVisual::MapBagVisual( MapBag::SharedPtr map_bag, Ogre::SceneManager *sceneManager,
                            Ogre::SceneNode *parentNode )
    : MapBagListener( std::move( map_bag ) )
{
  scene_manager_ = sceneManager;
  root_node_ = parentNode->createChildSceneNode();

  Ogre::MaterialManager &material_manager = Ogre::MaterialManager::getSingleton();
  static int index = 0;
  mesh_material_ =
      material_manager.create( "MapBagMeshMaterial" + std::to_string( index ), "rviz_rendering" );
  mesh_material_->setReceiveShadows( false );
  mesh_material_->setLightingEnabled( false );
  mesh_material_->setDepthBias( -0.5f, -0.5f );
  Ogre::Pass *mesh_pass = mesh_material_->getTechnique( 0 )->getPass( 0 );
  mesh_pass->setDepthWriteEnabled( true );
  mesh_pass->setDepthCheckEnabled( true );
  mesh_pass->setCullingMode( Ogre::CULL_NONE );
  mesh_pass->setSceneBlending( Ogre::SBT_REPLACE );

  map_plane_material_ = mesh_material_->clone( "MapBagPlaneMaterial" + std::to_string( index ) );
  Ogre::Pass *map_plane_pass = map_plane_material_->getTechnique( 0 )->getPass( 0 );
  map_plane_pass->setDepthWriteEnabled( false );
  map_plane_pass->setSceneBlending( Ogre::SBT_TRANSPARENT_ALPHA );

  ++index;
  grid_material_ =
      material_manager.create( "MapBagGridMaterial" + std::to_string( index ), "rviz_rendering" );
  Ogre::Technique *grid_technique = grid_material_->getTechnique( 0 );
  grid_technique->setLightingEnabled( true );
  Ogre::Pass *grid_pass = grid_technique->getPass( 0 );
  grid_pass->setPolygonMode( Ogre::PM_WIREFRAME );
  grid_pass->setCullingMode( Ogre::CULL_NONE );
  grid_pass->setDiffuse( 0, 0, 0, 0 );
  grid_pass->setEmissive( 0, 0, 0 );
  grid_pass->setSceneBlending( Ogre::SBT_REPLACE );

  for ( const auto &[_, map] : *mapBag() ) {
    map_visuals_.try_emplace( map, createMapVisual( map ) );
  }
  // Rendering happens in the first update() call, once intensity bounds are known.
}

MapBagVisual::~MapBagVisual()
{
  map_visuals_.clear();
  mesh_material_->unload();
  map_plane_material_->unload();
  grid_material_->unload();
  // Destroy the frame node.
  scene_manager_->destroySceneNode( root_node_ );
}

std::unique_ptr<MapVisual> MapBagVisual::createMapVisual( const Map::ConstSharedPtr &map )
{
  auto map_visual = std::make_unique<MapVisual>( root_node_, map );
  map_visual->setAlpha( alpha_ );
  map_visual->setColorGradientMethod( gradient_method_ );
  map_visual->setColorLayer( color_layer_ );
  map_visual->setColorMode( color_mode_ );
  map_visual->setFlatColor( flat_color_ );
  map_visual->setGridMaterial( grid_material_ );
  map_visual->setHeightLayer( height_layer_ );
  map_visual->setHeightLimit( height_limit_ );
  map_visual->setHeightTransformer( height_transformer_ );
  map_visual->setIntensityBounds( intensity_bounds_ );
  map_visual->setMeshMode( mesh_mode_ );
  map_visual->setTileConnectionMode( tile_connection_mode_ );
  map_visual->setMapPlaneColor( map_plane_color_ );
  map_visual->setMapPlaneMaterial( map_plane_material_ );
  map_visual->setMeshMaterial( mesh_material_ );
  map_visual->setMapPlaneGridCellSize( map_plane_grid_cell_size_ );
  map_visual->setShowGridLines( show_grid_lines_ );
  map_visual->setShowMapPlane( show_map_planes_ );
  return map_visual;
}

void MapBagVisual::setFramePosition( const Ogre::Vector3 &position )
{
  root_node_->setPosition( position );
}

void MapBagVisual::setFrameOrientation( const Ogre::Quaternion &orientation )
{
  root_node_->setOrientation( orientation );
}

void MapBagVisual::setAlpha( float value )
{
  alpha_ = value;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setAlpha( value ); }
  Ogre::Pass *grid_pass = grid_material_->getTechnique( 0 )->getPass( 0 );
  grid_pass->setDiffuse( 0, 0, 0, alpha_ );
  grid_pass->setSceneBlending( alpha_ < 0.999 ? Ogre::SBT_TRANSPARENT_ALPHA : Ogre::SBT_REPLACE );
  grid_pass->setDepthWriteEnabled( alpha_ >= 0.999 );
  Ogre::Pass *mesh_pass = mesh_material_->getTechnique( 0 )->getPass( 0 );
  mesh_pass->setSceneBlending( alpha_ < 0.999 ? Ogre::SBT_TRANSPARENT_ALPHA : Ogre::SBT_REPLACE );
  mesh_pass->setDepthWriteEnabled( alpha_ >= 0.999 );
  is_dirty_ = true;
}

void MapBagVisual::setColorGradientMethod( hector_math::coloring::GradientMethod method )
{
  gradient_method_ = method;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setColorGradientMethod( method ); }
  is_dirty_ = true;
}

void MapBagVisual::setColorLayer( const std::string &layer )
{
  color_layer_ = layer;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setColorLayer( layer ); }
  is_dirty_ = true;
}

void MapBagVisual::setColorMode( MapVisual::ColorMode color_mode )
{
  color_mode_ = color_mode;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setColorMode( color_mode ); }
  is_dirty_ = true;
}

void MapBagVisual::setFlatColor( const Ogre::ColourValue &color )
{
  flat_color_ = color;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setFlatColor( color ); }
  is_dirty_ = true;
}

void MapBagVisual::setGridColor( const Ogre::ColourValue &color )
{
  Ogre::Pass *grid_pass = grid_material_->getTechnique( 0 )->getPass( 0 );
  grid_pass->setDiffuse( color.r, color.g, color.b, alpha_ );
  grid_pass->setEmissive( color.r, color.g, color.b );
}

void MapBagVisual::setHeightLayer( const std::string &layer )
{
  height_layer_ = layer;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setHeightLayer( layer ); }
  is_dirty_ = true;
}

void MapBagVisual::setHeightLimit( float value )
{
  height_limit_ = value;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setHeightLimit( value ); }
  is_dirty_ = true;
}

void MapBagVisual::setHeightTransformer( MapVisual::HeightTransformer height_transformer )
{
  height_transformer_ = height_transformer;
  for ( const auto &[_, visual] : map_visuals_ ) {
    visual->setHeightTransformer( height_transformer );
  }
  is_dirty_ = true;
}

void MapBagVisual::setAutocomputeIntensityBounds( bool value )
{
  if ( autocompute_intensity_bounds_ == value )
    return;
  autocompute_intensity_bounds_ = value;
  is_dirty_ = true;
}

void MapBagVisual::setIntensityBounds( const IntensityBounds &bounds )
{
  if ( bounds == intensity_bounds_ )
    return;
  intensity_bounds_ = bounds;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setIntensityBounds( bounds ); }
  is_dirty_ = true;
}

void MapBagVisual::setMeshMode( MapVisual::MeshMode mode )
{
  mesh_mode_ = mode;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setMeshMode( mode ); }
  is_dirty_ = true;
}

void MapBagVisual::setTileConnectionMode( MapVisual::TileConnectionMode mode )
{
  tile_connection_mode_ = mode;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setTileConnectionMode( mode ); }
  is_dirty_ = true;
}

void MapBagVisual::setMapPlaneColor( const Ogre::ColourValue &color )
{
  map_plane_color_ = color;
  for ( const auto &[_, visual] : map_visuals_ ) visual->setMapPlaneColor( color );
}

void MapBagVisual::setMapPlaneGridCellSize( float value )
{
  map_plane_grid_cell_size_ = value;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setMapPlaneGridCellSize( value ); }
  is_dirty_ = true;
}

void MapBagVisual::setMapVisible( const std::string &id, bool visible )
{
  map_visuals_[mapBag()->getMap( id )]->setVisible( visible );
}

void MapBagVisual::setVisible( bool value ) { root_node_->setVisible( value ); }

void MapBagVisual::setShowGridLines( bool value )
{
  show_grid_lines_ = value;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setShowGridLines( value ); }
  is_dirty_ = true;
}

void MapBagVisual::setShowMapPlanes( bool visible )
{
  show_map_planes_ = visible;
  for ( const auto &[_, visual] : map_visuals_ ) { visual->setShowMapPlane( visible ); }
  is_dirty_ = true;
}

void MapBagVisual::update()
{
  // Drain events enqueued by the listener callbacks and apply them here on the main thread, where
  // all scene/visual creation and mutation must happen.
  std::vector<PendingMapEvent> events;
  {
    std::lock_guard lock( pending_events_mutex_ );
    events.swap( pending_events_ );
  }
  for ( const auto &event : events ) {
    std::visit( [this]( const auto &information ) { applyEvent( information ); }, event );
  }

  bool bounds_changed = false;
  if ( autocompute_intensity_bounds_ && color_mode_ == MapVisual::ColorMode::Intensity ) {
    IntensityBounds bounds;
    for ( const auto &[_, visual] : map_visuals_ ) {
      if ( is_dirty_ || visual->needsUpdate() )
        visual->updateIntensityDataBounds();
      bounds.merge( visual->intensityDataBounds() );
    }
    if ( bounds != intensity_bounds_ ) {
      intensity_bounds_ = bounds;
      for ( const auto &[_, visual] : map_visuals_ ) { visual->setIntensityBounds( bounds ); }
      bounds_changed = true;
    }
  }

  for ( const auto &[_, visual] : map_visuals_ ) {
    if ( is_dirty_ || bounds_changed || visual->needsUpdate() ) {
      visual->update();
    }
  }
  is_dirty_ = false;
}

void MapBagVisual::applyEvent( const map_bag::MapCreateInformation &information )
{
  map_visuals_.try_emplace( information.map, createMapVisual( information.map ) );
}

void MapBagVisual::applyEvent( const map_bag::MapUpdateInformation &information )
{
  auto it = map_visuals_.find( information.map );
  if ( it == map_visuals_.end() )
    return; // This should not happen
  it->second->requestUpdate();
}

void MapBagVisual::applyEvent( const map_bag::MapDeleteInformation &information )
{
  map_visuals_.erase( information.map );
}

void MapBagVisual::applyEvent( std::monostate ) { map_visuals_.clear(); }

void MapBagVisual::onMapCreated( const map_bag::MapCreateInformation &information ) noexcept
{
  std::lock_guard lock( pending_events_mutex_ );
  pending_events_.emplace_back( information );
}

void MapBagVisual::onMapUpdated( const map_bag::MapUpdateInformation &information ) noexcept
{
  std::lock_guard lock( pending_events_mutex_ );
  pending_events_.emplace_back( information );
}

void MapBagVisual::onMapDeleted( const map_bag::MapDeleteInformation &information ) noexcept
{
  std::lock_guard lock( pending_events_mutex_ );
  pending_events_.emplace_back( information );
}

void MapBagVisual::onMapBagCleared() noexcept
{
  std::lock_guard lock( pending_events_mutex_ );
  pending_events_.emplace_back( std::monostate{} );
}

} // namespace map_bag_rviz_plugin
