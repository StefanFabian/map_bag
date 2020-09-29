//
// Created by stefan on 15.05.24.
//

#ifndef MAP_RENDER_NODE_H
#define MAP_RENDER_NODE_H

#include <OgreSceneNode.h>
#include <hector_math/helpers/coloring.h>
#include <map_bag/map.hpp>

namespace map_bag_rviz_plugin
{
class IndexRenderable;

//! Min/max intensity values used to map intensity values to gradient colors.
struct IntensityBounds {
  float min = map_bag::UnknownValue;
  float max = map_bag::UnknownValue;

  //! Extends these bounds to include the other bounds. Unknown values are ignored.
  void merge( const IntensityBounds &other )
  {
    if ( !map_bag::IsUnknownValue( other.min ) &&
         ( map_bag::IsUnknownValue( min ) || other.min < min ) )
      min = other.min;
    if ( !map_bag::IsUnknownValue( other.max ) &&
         ( map_bag::IsUnknownValue( max ) || other.max > max ) )
      max = other.max;
  }
};

inline bool operator==( const IntensityBounds &a, const IntensityBounds &b )
{
  const auto equal = []( float x, float y ) {
    return map_bag::IsUnknownValue( x ) ? map_bag::IsUnknownValue( y )
                                        : !map_bag::IsUnknownValue( y ) && x == y;
  };
  return equal( a.min, b.min ) && equal( a.max, b.max );
}

inline bool operator!=( const IntensityBounds &a, const IntensityBounds &b ) { return !( a == b ); }

class MapVisual
{
public:
  enum class ColorMode : int { Flat, Intensity, Color };
  enum class HeightTransformer { Flat, Layer, Plane };
  enum class MeshMode : int { Mesh, Tiles };
  enum class TileConnectionMode : int { None, Direct, Full };
  //! Height limit value that disables the limit. Far above any elevation that can occur.
  static constexpr float NO_HEIGHT_LIMIT = 1e12f;

  explicit MapVisual( Ogre::SceneNode *parent, map_bag::Map::ConstSharedPtr map );

  ~MapVisual();

  void setAlpha( float value );
  void setColorGradientMethod( hector_math::coloring::GradientMethod method );
  void setColorLayer( std::string layer );
  void setColorMode( ColorMode color_mode );
  void setFlatColor( const Ogre::ColourValue &color );
  void setGridMaterial( const Ogre::MaterialPtr &material );
  void setHeightLayer( std::string layer );
  //! Clamp elevations to at most this many meters above the map plane.
  //! NO_HEIGHT_LIMIT disables the limit.
  void setHeightLimit( float value );
  void setHeightTransformer( MapVisual::HeightTransformer height_transformer );
  //! Set the bounds used to map intensity values to gradient colors.
  void setIntensityBounds( const IntensityBounds &bounds );
  void setMeshMode( MeshMode mode );
  void setTileConnectionMode( TileConnectionMode mode );
  void setMapPlaneColor( const Ogre::ColourValue &color );
  void setMapPlaneGridCellSize( float value );
  void setMapPlaneMaterial( const Ogre::MaterialPtr &material );
  void setMeshMaterial( const Ogre::MaterialPtr &material );
  void setShowGridLines( bool value );
  void setShowMapPlane( bool value );
  void setVisible( bool value );

  void update();

  bool needsUpdate() const;
  void requestUpdate();

  //! Recompute the min/max intensity values of this map's color layer.
  void updateIntensityDataBounds();

  //! Min/max intensity values of this map's color layer as of the last updateIntensityDataBounds().
  const IntensityBounds &intensityDataBounds() const { return data_bounds_; }

private:
  void updateVertexData( const map_bag::MapLayer::ConstSharedPtr &elevation_layer,
                         const map_bag::MapLayer::ConstSharedPtr &color_layer );
  void updateVertexDataTiles( const map_bag::MapLayer::ConstSharedPtr &elevation_layer,
                              const map_bag::MapLayer::ConstSharedPtr &color_layer );
  void updateIndexData( const Eigen::Ref<const hector_math::GridMapf> &elevation );
  void updateIndexDataTiles( const Eigen::Ref<const hector_math::GridMapf> &elevation );
  void updateMapPlane();

  Ogre::AxisAlignedBox bounding_box_;
  map_bag::Map::ConstSharedPtr map_;
  Ogre::SceneNode *parent_;
  Ogre::SceneNode *map_node_;
  std::unique_ptr<Ogre::VertexData> map_vertex_data_;
  std::unique_ptr<IndexRenderable> map_renderable_;
  std::unique_ptr<IndexRenderable> map_grid_renderable_;
  std::unique_ptr<Ogre::VertexData> map_plane_vertex_data_;
  std::unique_ptr<Ogre::ManualObject> map_plane_renderable_;
  std::unique_ptr<IndexRenderable> map_plane_grid_renderable_;
  Ogre::MaterialPtr map_plane_material_;
  std::string color_layer_ = "elevation";
  ColorMode color_mode_ = ColorMode::Intensity;
  std::string height_layer_ = "elevation";
  HeightTransformer height_transformer_ = HeightTransformer::Layer;
  float height_limit_ = NO_HEIGHT_LIMIT;
  MeshMode mesh_mode_ = MeshMode::Mesh;
  TileConnectionMode tile_connection_mode_ = TileConnectionMode::Full;
  Ogre::ColourValue flat_color_ = Ogre::ColourValue::White;
  Ogre::ColourValue map_plane_color_ = Ogre::ColourValue( 1.0f, 0.f, 0.f, 0.25f );
  hector_math::coloring::GradientMethod gradient_method_ =
      hector_math::coloring::DEFAULT_GRADIENT_METHOD;
  //! Bounds used to map intensity values to gradient colors. Set externally via setIntensityBounds.
  IntensityBounds intensity_bounds_;
  //! Min/max intensity values of this map's color layer, cached by updateIntensityDataBounds().
  IntensityBounds data_bounds_;
  /// Maximum capacity of the currently allocated vertex buffer.
  size_t vertex_buffer_capacity_ = 0;
  size_t map_plane_vertex_buffer_capacity_ = 0;
  float alpha_ = 1.0;
  bool visible_ = true;
  bool show_grid_lines_ = true;
  float map_plane_grid_cell_size_ = 1.0f;
  bool show_map_plane_ = false;
  bool needs_update_ = true;
};
} // namespace map_bag_rviz_plugin

#endif // MAP_RENDER_NODE_H
