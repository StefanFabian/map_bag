//
// Created by stefan on 15.05.24.
//

#include "map_bag_rviz_plugin/map_visual.hpp"

#include "helpers.hpp"
#include "map_bag_rviz_plugin/index_renderable.hpp"

#include <hector_math/math/operations.h>
#include <map_bag/math/index.hpp>

#include <OgreHardwareBufferManager.h>
#include <OgreManualObject.h>
#include <OgreRenderQueue.h>
#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>

using namespace map_bag;
using namespace Ogre;

namespace map_bag_rviz_plugin
{
MapVisual::MapVisual( SceneNode *parent, Map::ConstSharedPtr map )
    : map_( std::move( map ) ), parent_( parent )
{
  map_node_ = parent_->createChildSceneNode();
  map_vertex_data_ = std::make_unique<VertexData>();

  VertexDeclaration *decl = map_vertex_data_->vertexDeclaration;
  decl->addElement( 0, 0, VET_FLOAT3, VES_POSITION );
  // decl->addElement( 0, 3 * sizeof( Real ), VET_FLOAT3, VES_NORMAL );
  decl->addElement( 1, 0, VET_UBYTE4_NORM, VES_DIFFUSE );

  map_renderable_ =
      std::make_unique<IndexRenderable>( map_vertex_data_.get(), RenderOperation::OT_TRIANGLE_LIST );
  map_node_->attachObject( map_renderable_.get() );
  map_grid_renderable_ =
      std::make_unique<IndexRenderable>( map_vertex_data_.get(), RenderOperation::OT_LINE_LIST );
  map_node_->attachObject( map_grid_renderable_.get() );

  std::stringstream map_plane_renderable_id;
  map_plane_renderable_id << "map_plane_" << map_->id();
  map_plane_renderable_ = std::make_unique<Ogre::ManualObject>( map_plane_renderable_id.str() );
  map_plane_renderable_->setDynamic( true );
  map_node_->attachObject( map_plane_renderable_.get() );
  map_plane_vertex_data_ = std::make_unique<VertexData>();
  decl = map_plane_vertex_data_->vertexDeclaration;
  decl->addElement( 0, 0, VET_FLOAT3, VES_POSITION );
  map_plane_grid_renderable_ = std::make_unique<IndexRenderable>( map_plane_vertex_data_.get(),
                                                                  RenderOperation::OT_LINE_LIST );
  map_node_->attachObject( map_plane_grid_renderable_.get() );
  map_plane_renderable_->setVisible( show_map_plane_ );
  map_plane_grid_renderable_->setVisible( show_map_plane_ );
}

MapVisual::~MapVisual() { parent_->removeAndDestroyChild( map_node_ ); }

void MapVisual::setAlpha( float value ) { alpha_ = value; }

void MapVisual::setColorGradientMethod( hector_math::coloring::GradientMethod method )
{
  gradient_method_ = method;
}

void MapVisual::setColorLayer( std::string layer ) { color_layer_ = std::move( layer ); }

void MapVisual::setColorMode( ColorMode color_mode ) { color_mode_ = color_mode; }

void MapVisual::setFlatColor( const Ogre::ColourValue &color ) { flat_color_ = color; }

void MapVisual::setGridMaterial( const MaterialPtr &material )
{
  map_grid_renderable_->setMaterial( material );
  map_plane_grid_renderable_->setMaterial( material );
}

void MapVisual::setHeightLayer( std::string layer ) { height_layer_ = std::move( layer ); }

void MapVisual::setHeightLimit( float value ) { height_limit_ = value; }

void MapVisual::setHeightTransformer( MapVisual::HeightTransformer height_transformer )
{
  height_transformer_ = height_transformer;
}

void MapVisual::setIntensityBounds( const IntensityBounds &bounds ) { intensity_bounds_ = bounds; }

void MapVisual::setMeshMode( MeshMode mode ) { mesh_mode_ = mode; }

void MapVisual::setTileConnectionMode( TileConnectionMode mode ) { tile_connection_mode_ = mode; }

void MapVisual::setMapPlaneColor( const ColourValue &color ) { map_plane_color_ = color; }

void MapVisual::setMapPlaneGridCellSize( float value ) { map_plane_grid_cell_size_ = value; }

void MapVisual::setMapPlaneMaterial( const MaterialPtr &material )
{
  map_plane_material_ = material;
}

void MapVisual::setMeshMaterial( const MaterialPtr &material )
{
  map_renderable_->setMaterial( material );
}

void MapVisual::setShowGridLines( bool value )
{
  show_grid_lines_ = value;
  map_grid_renderable_->setVisible( visible_ && value );
}

void MapVisual::setShowMapPlane( bool value )
{
  show_map_plane_ = value;
  map_plane_renderable_->setVisible( visible_ && value );
  map_plane_grid_renderable_->setVisible( visible_ && value );
}

void MapVisual::setVisible( bool value )
{
  visible_ = value;
  map_node_->setVisible( value, false );
  map_grid_renderable_->setVisible( value && show_grid_lines_ );
  map_plane_renderable_->setVisible( value && show_map_plane_ );
  map_plane_grid_renderable_->setVisible( value && show_map_plane_ );
}

namespace
{
void computeRobustMinAndMax( const Eigen::Ref<const hector_math::GridMapf> &data, float &min,
                             float &max )
{
  for ( Eigen::Index col = 0; col < data.cols(); ++col ) {
    for ( Eigen::Index row = 0; row < data.rows(); ++row ) {
      const float intensity = data( row, col );
      if ( map_bag::IsUnknownValue( min ) ||
           ( !map_bag::IsUnknownValue( intensity ) && intensity < min ) ) {
        min = intensity;
      }
      if ( map_bag::IsUnknownValue( max ) ||
           ( !map_bag::IsUnknownValue( intensity ) && intensity > max ) ) {
        max = intensity;
      }
    }
  }
}

void vbWritePosition( Real *&p_vertex_buffer, const Vector3 &position )
{
  *p_vertex_buffer++ = position.x;
  *p_vertex_buffer++ = position.y;
  *p_vertex_buffer++ = position.z;
}

void vbWriteColor( uint32_t *&p_vertex_buffer, const hector_math::coloring::RGBA &color,
                   float alpha = 1.0f )
{
  const auto ua =
      static_cast<uint8_t>( hector_math::clamp( alpha * static_cast<float>( color.a ), 0.f, 255.f ) );
  *p_vertex_buffer++ = ( ua << 24 ) | ( color.b << 16 ) | ( color.g << 8 ) | color.r;
}

void vbWriteColor( uint32_t *&p_vertex_buffer, const ColourValue &color, float alpha = 1.0f )
{
  const auto ur = static_cast<uint8_t>( color.r * 255.0f );
  const auto ug = static_cast<uint8_t>( color.g * 255.0f );
  const auto ub = static_cast<uint8_t>( color.b * 255.0f );
  const auto ua = static_cast<uint8_t>( std::clamp( color.a * alpha, 0.0f, 1.0f ) * 255.0f );

  *p_vertex_buffer++ = ( ua << 24 ) | ( ub << 16 ) | ( ug << 8 ) | ur;
}

void ibWriteVertex( uint32_t *&p_index_buffer, size_t &index_count, uint32_t a, uint32_t b,
                    uint32_t c )
{
  *p_index_buffer++ = a;
  *p_index_buffer++ = b;
  *p_index_buffer++ = c;
  index_count += 3;
}

void ibWriteLine( uint32_t *&p_index_buffer, size_t &index_count, uint32_t a, uint32_t b )
{
  *p_index_buffer++ = a;
  *p_index_buffer++ = b;
  index_count += 2;
}

uint8_t unknownToBit( const float value ) { return IsUnknownValue( value ) ? 0 : 1; }
} // namespace

void MapVisual::update()
{
  needs_update_ = false;
  const auto &elevation_layer = map_->getLayer( height_layer_ );
  const auto &color_layer =
      color_mode_ == ColorMode::Flat ? elevation_layer : map_->getLayer( color_layer_ );
  if ( elevation_layer != nullptr ) {
    const auto &effective_color_layer = color_layer != nullptr ? color_layer : elevation_layer;
    if ( color_layer == nullptr ) {
      std::stringstream ss;
      for ( const auto &[name, _] : map_->layers() ) { ss << name << ", "; }
      static rclcpp::Clock steady_clock_{ RCL_STEADY_TIME };
      RCLCPP_WARN_THROTTLE(
          rclcpp::get_logger( "map_bag_rviz_plugin" ), steady_clock_, 5000,
          "Color layer '%s' not found, using height layer '%s' instead. Available layers: %s",
          color_layer_.c_str(), height_layer_.c_str(), ss.str().c_str() );
      color_layer_ = height_layer_;
    }
    if ( mesh_mode_ == MeshMode::Tiles ) {
      updateVertexDataTiles( elevation_layer, effective_color_layer );
      updateIndexDataTiles( elevation_layer->data() );
    } else {
      updateVertexData( elevation_layer, effective_color_layer );
      updateIndexData( elevation_layer->data() );
    }
    setVisible( visible_ );
  } else {
    map_node_->setVisible( false );
  }
  updateMapPlane();
}

void MapVisual::updateVertexData( const map_bag::MapLayer::ConstSharedPtr &elevation_layer,
                                  const map_bag::MapLayer::ConstSharedPtr &color_layer )
{
  using hector_math::coloring::RGBA;
  const auto &elevation = elevation_layer->data();
  const auto &color = color_layer->data();
  const Eigen::Index cols = elevation.cols();
  const Eigen::Index rows = elevation.rows();

  // Resize vertex buffer if necessary
  if ( const size_t new_vertex_buffer_capacity = bit_ceil( rows * cols );
       new_vertex_buffer_capacity != vertex_buffer_capacity_ ) {
    vertex_buffer_capacity_ = new_vertex_buffer_capacity;
    HardwareVertexBufferSharedPtr vbuf = HardwareBufferManager::getSingleton().createVertexBuffer(
        map_vertex_data_->vertexDeclaration->getVertexSize( 0 ), vertex_buffer_capacity_,
        HardwareBuffer::HBU_DYNAMIC_WRITE_ONLY );
    HardwareVertexBufferSharedPtr cbuf = HardwareBufferManager::getSingleton().createVertexBuffer(
        VertexElement::getTypeSize( VertexElementType::VET_COLOUR ), vertex_buffer_capacity_,
        HardwareBuffer::HBU_DYNAMIC_WRITE_ONLY );

    map_vertex_data_->vertexBufferBinding->setBinding( 0, vbuf );
    map_vertex_data_->vertexBufferBinding->setBinding( 1, cbuf );
  }

  HardwareVertexBufferSharedPtr vbuf = map_vertex_data_->vertexBufferBinding->getBuffer( 0 );
  HardwareVertexBufferSharedPtr cbuf = map_vertex_data_->vertexBufferBinding->getBuffer( 1 );
  HardwareBufferLockGuard vbuf_lock( vbuf, HardwareBuffer::HBL_DISCARD );
  HardwareBufferLockGuard cbuf_lock( cbuf, HardwareBuffer::HBL_DISCARD );
  Eigen::Index valid_min_row = rows;
  Eigen::Index valid_min_col = cols;
  Eigen::Index valid_max_row = 0;
  Eigen::Index valid_max_col = 0;

  const hector_math::Vector3f &origin = map_->origin().cast<float>();
  hector_math::Vector3f start = origin;
  start.topRows<2>() -= ( map_->size().cast<float>() / 2 ).matrix();
  const auto gradient_x = static_cast<float>( map_->gradientX() * elevation_layer->resolution() );
  const auto gradient_y = static_cast<float>( map_->gradientY() * elevation_layer->resolution() );
  start.z() -= static_cast<float>( ( rows - 1 ) / 2.0 ) * gradient_x +
               static_cast<float>( ( cols - 1 ) / 2.0 ) * gradient_y;

  // Cross-resolution color sampling: map height grid indices to color grid indices
  const int height_rf = elevation_layer->resolutionFactor();
  const int color_rf = color_layer->resolutionFactor();

  auto *p_vertex_buffer = static_cast<Real *>( vbuf_lock.pData );
  auto *p_color_buffer = static_cast<uint32_t *>( cbuf_lock.pData );
  float height_min = std::numeric_limits<float>::max();
  float height_max = std::numeric_limits<float>::lowest();
  for ( Eigen::Index col = 0; col < cols; ++col ) {
    float plane_z = start.z() + col * gradient_y;
    for ( Eigen::Index row = 0; row < rows; ++row, plane_z += gradient_x ) {
      float height = elevation( row, col );
      if ( height_transformer_ == HeightTransformer::Layer && !IsUnknownValue( height ) ) {
        valid_min_row = std::min( valid_min_row, row );
        valid_min_col = std::min( valid_min_col, col );
        valid_max_row = std::max( valid_max_row, row );
        valid_max_col = std::max( valid_max_col, col );
        height = std::min( height, plane_z + height_limit_ );
      } else {
        height = height_transformer_ == HeightTransformer::Flat ? origin.z() : plane_z;
      }
      height_min = std::min( height_min, height );
      height_max = std::max( height_max, height );

      // Use the elevation layer's own resolution for vertex positioning
      const hector_math::Vector2f position =
          map_bag::math::indexToCoordinate( map_->origin2D(), rows, cols, row, col,
                                            elevation_layer->resolution() )
              .cast<float>();
      vbWritePosition( p_vertex_buffer, { position.x(), position.y(), height } );
      switch ( color_mode_ ) {
      case ColorMode::Flat:
        vbWriteColor( p_color_buffer, flat_color_, alpha_ );
        break;
      case ColorMode::Intensity: {
        // Map height grid index to color grid index for cross-resolution sampling
        Eigen::Index color_row = row * height_rf / color_rf;
        Eigen::Index color_col = col * height_rf / color_rf;
        color_row = std::min( color_row, color.rows() - 1 );
        color_col = std::min( color_col, color.cols() - 1 );
        const float intensity = color( color_row, color_col );
        const RGBA color_value =
            map_bag::IsUnknownValue( intensity )
                ? RGBA( 0, 0, 0, 0 )
                : hector_math::coloring::gradientColor( intensity, intensity_bounds_.min,
                                                        intensity_bounds_.max, gradient_method_ )
                      .toRGBA();
        vbWriteColor( p_color_buffer, color_value, alpha_ );
        break;
      }
      case ColorMode::Color:
        // TODO
        vbWriteColor( p_color_buffer, flat_color_, alpha_ );
        break;
      }
    }
  }

  map_vertex_data_->vertexCount = cols * rows;

  if ( valid_min_col > valid_max_col || map_->boundingBox().isEmpty() ) {
    bounding_box_.setExtents( Vector3::ZERO, Vector3::ZERO );
    return;
  }

  hector_math::Vector2f valid_min_position =
      map_bag::math::indexToCoordinate( map_->origin2D(), rows, cols, valid_min_row, valid_min_col,
                                        elevation_layer->resolution() )
          .cast<float>();
  hector_math::Vector2f valid_max_position =
      map_bag::math::indexToCoordinate( map_->origin2D(), rows, cols, valid_max_row + 1,
                                        valid_max_col + 1, elevation_layer->resolution() )
          .cast<float>();
  bounding_box_.setExtents( { valid_min_position.x(), valid_min_position.y(), height_min },
                            { valid_max_position.x(), valid_max_position.y(), height_max } );
}

void MapVisual::updateIndexData( const Eigen::Ref<const hector_math::GridMapf> &elevation )
{
  const Eigen::Index cols = elevation.cols();
  const Eigen::Index rows = elevation.rows();

  // Fill index buffers for mesh and grid
  HardwareBufferLockGuard mesh_ibuf_lock =
      map_renderable_->beginUpdate( 6 * ( cols - 1 ) * ( rows - 1 ) );
  HardwareBufferLockGuard grid_ibuf_lock = map_grid_renderable_->beginUpdate( 2 * 4 * rows * cols );
  auto *p_mesh_ib = static_cast<uint32_t *>( mesh_ibuf_lock.pData );
  auto *p_grid_ib = static_cast<uint32_t *>( grid_ibuf_lock.pData );
  size_t mesh_index_count = 0;
  size_t grid_index_count = 0;
  for ( Eigen::Index col = 0; col < cols - 1; ++col ) {
    for ( Eigen::Index row = 0; row < rows - 1; ++row ) {
      // We go over with a grid of 2x2 cells and draw the lines between them if they are not unknown
      // a b
      // c d
      const float a = elevation( row, col );
      const float b = elevation( row, col + 1 );
      const float c = elevation( row + 1, col );
      const float d = elevation( row + 1, col + 1 );
      const uint8_t config = ( unknownToBit( a ) << 3 ) | ( unknownToBit( b ) << 2 ) |
                             ( unknownToBit( c ) << 1 ) | unknownToBit( d );
      // Compute indices in the vertex buffer
      const uint32_t a_index = col * rows + row;
      const uint32_t b_index = ( col + 1 ) * rows + row;
      const uint32_t c_index = col * rows + row + 1;
      const uint32_t d_index = ( col + 1 ) * rows + row + 1;
      switch ( config ) {
      case 7: // b, c, d valid
        ibWriteVertex( p_mesh_ib, mesh_index_count, b_index, c_index, d_index );
        ibWriteLine( p_grid_ib, grid_index_count, b_index, c_index );
        ibWriteLine( p_grid_ib, grid_index_count, c_index, d_index );
        ibWriteLine( p_grid_ib, grid_index_count, d_index, b_index );
        break;
      case 11: // a, c, d valid
        ibWriteVertex( p_mesh_ib, mesh_index_count, a_index, c_index, d_index );
        ibWriteLine( p_grid_ib, grid_index_count, a_index, c_index );
        ibWriteLine( p_grid_ib, grid_index_count, c_index, d_index );
        ibWriteLine( p_grid_ib, grid_index_count, d_index, a_index );
        break;
      case 13: // a, b, d valid
        ibWriteVertex( p_mesh_ib, mesh_index_count, a_index, b_index, d_index );
        ibWriteLine( p_grid_ib, grid_index_count, a_index, b_index );
        ibWriteLine( p_grid_ib, grid_index_count, b_index, d_index );
        ibWriteLine( p_grid_ib, grid_index_count, d_index, a_index );
        break;
      case 14: // a, b, c valid
        ibWriteVertex( p_mesh_ib, mesh_index_count, a_index, b_index, c_index );
        ibWriteLine( p_grid_ib, grid_index_count, a_index, b_index );
        ibWriteLine( p_grid_ib, grid_index_count, b_index, c_index );
        ibWriteLine( p_grid_ib, grid_index_count, c_index, a_index );
        break;
      case 15:
        // All 4 valid, we have two options now, to connect (a, b, d and a, c, d) or (a, b, c and b,
        // c, d) We choose which one based on the bigger difference between a and d and b and c
        if ( std::abs( a - d ) > std::abs( b - c ) ) {
          ibWriteVertex( p_mesh_ib, mesh_index_count, a_index, b_index, d_index );
          ibWriteVertex( p_mesh_ib, mesh_index_count, a_index, c_index, d_index );
        } else {
          ibWriteVertex( p_mesh_ib, mesh_index_count, a_index, b_index, c_index );
          ibWriteVertex( p_mesh_ib, mesh_index_count, b_index, c_index, d_index );
        }
        ibWriteLine( p_grid_ib, grid_index_count, a_index, b_index );
        ibWriteLine( p_grid_ib, grid_index_count, b_index, d_index );
        ibWriteLine( p_grid_ib, grid_index_count, d_index, c_index );
        ibWriteLine( p_grid_ib, grid_index_count, c_index, a_index );
        break;
      default:
        break;
      }
    }
  }

  map_renderable_->finishUpdate( mesh_index_count, bounding_box_ );
  map_grid_renderable_->finishUpdate( grid_index_count, bounding_box_ );
  mesh_ibuf_lock.unlock();
  grid_ibuf_lock.unlock();
}

void MapVisual::updateVertexDataTiles( const map_bag::MapLayer::ConstSharedPtr &elevation_layer,
                                       const map_bag::MapLayer::ConstSharedPtr &color_layer )
{
  using hector_math::coloring::RGBA;
  const auto &elevation = elevation_layer->data();
  const auto &color = color_layer->data();
  const Eigen::Index cols = elevation.cols();
  const Eigen::Index rows = elevation.rows();
  const auto tile_size_2 = static_cast<float>( elevation_layer->resolution() ) * 0.9f / 2.0f;

  // 4 vertices per cell
  if ( const size_t new_vertex_buffer_capacity = bit_ceil( 4 * rows * cols );
       new_vertex_buffer_capacity != vertex_buffer_capacity_ ) {
    vertex_buffer_capacity_ = new_vertex_buffer_capacity;
    HardwareVertexBufferSharedPtr vbuf = HardwareBufferManager::getSingleton().createVertexBuffer(
        map_vertex_data_->vertexDeclaration->getVertexSize( 0 ), vertex_buffer_capacity_,
        HardwareBuffer::HBU_DYNAMIC_WRITE_ONLY );
    HardwareVertexBufferSharedPtr cbuf = HardwareBufferManager::getSingleton().createVertexBuffer(
        VertexElement::getTypeSize( VertexElementType::VET_COLOUR ), vertex_buffer_capacity_,
        HardwareBuffer::HBU_DYNAMIC_WRITE_ONLY );
    map_vertex_data_->vertexBufferBinding->setBinding( 0, vbuf );
    map_vertex_data_->vertexBufferBinding->setBinding( 1, cbuf );
  }

  HardwareVertexBufferSharedPtr vbuf = map_vertex_data_->vertexBufferBinding->getBuffer( 0 );
  HardwareVertexBufferSharedPtr cbuf = map_vertex_data_->vertexBufferBinding->getBuffer( 1 );
  HardwareBufferLockGuard vbuf_lock( vbuf, HardwareBuffer::HBL_DISCARD );
  HardwareBufferLockGuard cbuf_lock( cbuf, HardwareBuffer::HBL_DISCARD );
  Eigen::Index valid_min_row = rows;
  Eigen::Index valid_min_col = cols;
  Eigen::Index valid_max_row = 0;
  Eigen::Index valid_max_col = 0;

  const hector_math::Vector3f &origin = map_->origin().cast<float>();
  hector_math::Vector3f start = origin;
  start.topRows<2>() -= ( map_->size().cast<float>() / 2 ).matrix();
  const auto gradient_x = static_cast<float>( map_->gradientX() * elevation_layer->resolution() );
  const auto gradient_y = static_cast<float>( map_->gradientY() * elevation_layer->resolution() );
  start.z() -= static_cast<float>( ( rows - 1 ) / 2.0 ) * gradient_x +
               static_cast<float>( ( cols - 1 ) / 2.0 ) * gradient_y;

  const int height_rf = elevation_layer->resolutionFactor();
  const int color_rf = color_layer->resolutionFactor();

  auto *p_vertex_buffer = static_cast<Real *>( vbuf_lock.pData );
  auto *p_color_buffer = static_cast<uint32_t *>( cbuf_lock.pData );
  float height_min = std::numeric_limits<float>::max();
  float height_max = std::numeric_limits<float>::lowest();
  for ( Eigen::Index col = 0; col < cols; ++col ) {
    float plane_z = start.z() + col * gradient_y;
    for ( Eigen::Index row = 0; row < rows; ++row, plane_z += gradient_x ) {
      float height = elevation( row, col );
      if ( height_transformer_ == HeightTransformer::Layer && !IsUnknownValue( height ) ) {
        valid_min_row = std::min( valid_min_row, row );
        valid_min_col = std::min( valid_min_col, col );
        valid_max_row = std::max( valid_max_row, row );
        valid_max_col = std::max( valid_max_col, col );
        height = std::min( height, plane_z + height_limit_ );
      } else {
        height = height_transformer_ == HeightTransformer::Flat ? origin.z() : plane_z;
      }
      height_min = std::min( height_min, height );
      height_max = std::max( height_max, height );

      const hector_math::Vector2f position =
          map_bag::math::indexToCoordinate( map_->origin2D(), rows, cols, row, col,
                                            elevation_layer->resolution() )
              .cast<float>();
      const float cx = position.x();
      const float cy = position.y();

      // v0 = bottom-left, v1 = bottom-right, v2 = top-right, v3 = top-left
      vbWritePosition( p_vertex_buffer, { cx - tile_size_2, cy - tile_size_2, height } );
      vbWritePosition( p_vertex_buffer, { cx + tile_size_2, cy - tile_size_2, height } );
      vbWritePosition( p_vertex_buffer, { cx + tile_size_2, cy + tile_size_2, height } );
      vbWritePosition( p_vertex_buffer, { cx - tile_size_2, cy + tile_size_2, height } );

      // Compute color once, write to all 4 vertices
      uint32_t color_value_packed = 0;
      bool color_handled = false;
      switch ( color_mode_ ) {
      case ColorMode::Flat: {
        for ( int i = 0; i < 4; ++i ) vbWriteColor( p_color_buffer, flat_color_, alpha_ );
        color_handled = true;
        break;
      }
      case ColorMode::Intensity: {
        Eigen::Index color_row = row * height_rf / color_rf;
        Eigen::Index color_col = col * height_rf / color_rf;
        color_row = std::min( color_row, color.rows() - 1 );
        color_col = std::min( color_col, color.cols() - 1 );
        const float intensity = color( color_row, color_col );
        const RGBA rgba =
            map_bag::IsUnknownValue( intensity )
                ? RGBA( 0, 0, 0, 0 )
                : hector_math::coloring::gradientColor( intensity, intensity_bounds_.min,
                                                        intensity_bounds_.max, gradient_method_ )
                      .toRGBA();
        const auto ua = static_cast<uint8_t>(
            hector_math::clamp( alpha_ * static_cast<float>( rgba.a ), 0.f, 255.f ) );
        color_value_packed = ( ua << 24 ) | ( rgba.b << 16 ) | ( rgba.g << 8 ) | rgba.r;
        break;
      }
      case ColorMode::Color:
      default: {
        // TODO: proper color mode
        for ( int i = 0; i < 4; ++i ) vbWriteColor( p_color_buffer, flat_color_, alpha_ );
        color_handled = true;
        break;
      }
      }
      if ( !color_handled ) {
        for ( int i = 0; i < 4; ++i ) *p_color_buffer++ = color_value_packed;
      }
    }
  }

  map_vertex_data_->vertexCount = 4 * cols * rows;

  if ( valid_min_col > valid_max_col || map_->boundingBox().isEmpty() ) {
    bounding_box_.setExtents( Vector3::ZERO, Vector3::ZERO );
    return;
  }

  hector_math::Vector2f valid_min_position =
      map_bag::math::indexToCoordinate( map_->origin2D(), rows, cols, valid_min_row, valid_min_col,
                                        elevation_layer->resolution() )
          .cast<float>();
  hector_math::Vector2f valid_max_position =
      map_bag::math::indexToCoordinate( map_->origin2D(), rows, cols, valid_max_row + 1,
                                        valid_max_col + 1, elevation_layer->resolution() )
          .cast<float>();
  bounding_box_.setExtents( { valid_min_position.x(), valid_min_position.y(), height_min },
                            { valid_max_position.x(), valid_max_position.y(), height_max } );
}

void MapVisual::updateIndexDataTiles( const Eigen::Ref<const hector_math::GridMapf> &elevation )
{
  const Eigen::Index cols = elevation.cols();
  const Eigen::Index rows = elevation.rows();
  const bool connect_direct = tile_connection_mode_ != TileConnectionMode::None;
  const bool connect_full = tile_connection_mode_ == TileConnectionMode::Full;

  // Upper bound for indices:
  // Tile quads: 6 per cell, direct connections: 6 per edge (2 directions), corner fills: 6 per corner
  const size_t max_mesh_indices = 6 * rows * cols + ( connect_direct ? 6 * 2 * rows * cols : 0 ) +
                                  ( connect_full ? 6 * ( rows - 1 ) * ( cols - 1 ) : 0 );
  // Grid lines: 8 per tile, 4 per direct connection, 4 per corner fill
  const size_t max_grid_indices = 8 * rows * cols + ( connect_direct ? 4 * 2 * rows * cols : 0 ) +
                                  ( connect_full ? 4 * ( rows - 1 ) * ( cols - 1 ) : 0 );

  HardwareBufferLockGuard mesh_ibuf_lock = map_renderable_->beginUpdate( max_mesh_indices );
  HardwareBufferLockGuard grid_ibuf_lock = map_grid_renderable_->beginUpdate( max_grid_indices );
  auto *p_mesh_ib = static_cast<uint32_t *>( mesh_ibuf_lock.pData );
  auto *p_grid_ib = static_cast<uint32_t *>( grid_ibuf_lock.pData );
  size_t mesh_index_count = 0;
  size_t grid_index_count = 0;

  // Helper: base vertex index for cell (row, col). Layout is col-major with 4 verts per cell.
  auto cellBase = [rows]( Eigen::Index row, Eigen::Index col ) -> uint32_t {
    return static_cast<uint32_t>( 4 * ( col * rows + row ) );
  };

  // 1. Tile quads for each known cell
  for ( Eigen::Index col = 0; col < cols; ++col ) {
    for ( Eigen::Index row = 0; row < rows; ++row ) {
      if ( IsUnknownValue( elevation( row, col ) ) )
        continue;
      const uint32_t b = cellBase( row, col );
      // Quad: v0, v1, v2, v3
      ibWriteVertex( p_mesh_ib, mesh_index_count, b + 0, b + 1, b + 2 );
      ibWriteVertex( p_mesh_ib, mesh_index_count, b + 0, b + 2, b + 3 );
      // Grid lines around tile
      ibWriteLine( p_grid_ib, grid_index_count, b + 0, b + 1 );
      ibWriteLine( p_grid_ib, grid_index_count, b + 1, b + 2 );
      ibWriteLine( p_grid_ib, grid_index_count, b + 2, b + 3 );
      ibWriteLine( p_grid_ib, grid_index_count, b + 3, b + 0 );
    }
  }

  if ( connect_direct ) {
    // 2. Horizontal connections (col to col+1)
    for ( Eigen::Index col = 0; col < cols - 1; ++col ) {
      for ( Eigen::Index row = 0; row < rows; ++row ) {
        if ( IsUnknownValue( elevation( row, col ) ) || IsUnknownValue( elevation( row, col + 1 ) ) )
          continue;
        const uint32_t a = cellBase( row, col );
        const uint32_t b = cellBase( row, col + 1 );
        // A's +y edge (a+3, a+2) to B's -y edge (b+1, b+0)
        // a+2=(cx+q,cy+q), a+3=(cx-q,cy+q), b+0=(cx-q,cy+3q), b+1=(cx+q,cy+3q)
        ibWriteVertex( p_mesh_ib, mesh_index_count, a + 3, b + 0, b + 1 );
        ibWriteVertex( p_mesh_ib, mesh_index_count, a + 3, b + 1, a + 2 );
        ibWriteLine( p_grid_ib, grid_index_count, a + 3, b + 0 );
        ibWriteLine( p_grid_ib, grid_index_count, a + 2, b + 1 );
      }
    }

    // 3. Vertical connections (row to row+1)
    for ( Eigen::Index col = 0; col < cols; ++col ) {
      for ( Eigen::Index row = 0; row < rows - 1; ++row ) {
        if ( IsUnknownValue( elevation( row, col ) ) || IsUnknownValue( elevation( row + 1, col ) ) )
          continue;
        const uint32_t a = cellBase( row, col );
        const uint32_t c = cellBase( row + 1, col );
        // A's row+1 edge (a+0, a+3) to C's row edge (c+1, c+2)
        // a+0=bottom-left, a+3=top-left (increasing row = decreasing y? depends on coordinate)
        // Actually: row increases => x increases in indexToCoordinate
        // v0=(cx-q,cy-q), v1=(cx+q,cy-q) are at lower x side
        // So a's "next row" edge is v0,v3 (the -x side), c's opposite edge is v1,v2 (the +x side)?
        // No: row increases, position.x() changes. Let me think again.
        // indexToCoordinate: row maps to x. So row+1 has higher x.
        // v0=(cx-q,cy-q), v1=(cx+q,cy-q): v1 is at +x, v0 at -x
        // For cell A at row, its +x edge is v1,v2. For cell C at row+1, its -x edge is v0,v3.
        ibWriteVertex( p_mesh_ib, mesh_index_count, a + 1, c + 0, c + 3 );
        ibWriteVertex( p_mesh_ib, mesh_index_count, a + 1, c + 3, a + 2 );
        ibWriteLine( p_grid_ib, grid_index_count, a + 1, c + 0 );
        ibWriteLine( p_grid_ib, grid_index_count, a + 2, c + 3 );
      }
    }
  }

  if ( connect_full ) {
    // 4. Corner fills for 2x2 groups
    // For group (r,c), (r,c+1), (r+1,c), (r+1,c+1):
    // The corner gap involves:
    //   A(r,c) corner vertex: a+2 (top-right = +x,+y)
    //     Wait, let me reconsider. row->x, col->y.
    //     v0=(cx-q,cy-q), v1=(cx+q,cy-q), v2=(cx+q,cy+q), v3=(cx-q,cy+q)
    //   A(r,c):     +x,+y corner = v2 = a+2
    //   B(r,c+1):   +x,-y corner = v1 = b+1
    //   C(r+1,c):   -x,+y corner = v3 = c+3
    //   D(r+1,c+1): -x,-y corner = v0 = d+0
    for ( Eigen::Index col = 0; col < cols - 1; ++col ) {
      for ( Eigen::Index row = 0; row < rows - 1; ++row ) {
        const float va = elevation( row, col );
        const float vb = elevation( row, col + 1 );
        const float vc = elevation( row + 1, col );
        const float vd = elevation( row + 1, col + 1 );
        const uint8_t config = ( unknownToBit( va ) << 3 ) | ( unknownToBit( vb ) << 2 ) |
                               ( unknownToBit( vc ) << 1 ) | unknownToBit( vd );

        if ( config < 7 )
          continue; // Need at least 3 known cells for a corner triangle

        const uint32_t a_corner = cellBase( row, col ) + 2;
        const uint32_t b_corner = cellBase( row, col + 1 ) + 1;
        const uint32_t c_corner = cellBase( row + 1, col ) + 3;
        const uint32_t d_corner = cellBase( row + 1, col + 1 ) + 0;

        switch ( config ) {
        case 7: // b, c, d known
          ibWriteVertex( p_mesh_ib, mesh_index_count, b_corner, c_corner, d_corner );
          ibWriteLine( p_grid_ib, grid_index_count, b_corner, c_corner );
          break;
        case 11: // a, c, d known
          ibWriteVertex( p_mesh_ib, mesh_index_count, a_corner, c_corner, d_corner );
          ibWriteLine( p_grid_ib, grid_index_count, a_corner, d_corner );
          break;
        case 13: // a, b, d known
          ibWriteVertex( p_mesh_ib, mesh_index_count, a_corner, d_corner, b_corner );
          ibWriteLine( p_grid_ib, grid_index_count, a_corner, d_corner );
          break;
        case 14: // a, b, c known
          ibWriteVertex( p_mesh_ib, mesh_index_count, a_corner, c_corner, b_corner );
          ibWriteLine( p_grid_ib, grid_index_count, b_corner, c_corner );
          break;
        case 15: // all known - 2 triangles
          ibWriteVertex( p_mesh_ib, mesh_index_count, a_corner, d_corner, b_corner );
          ibWriteVertex( p_mesh_ib, mesh_index_count, a_corner, c_corner, d_corner );
          break;
        default:
          break;
        }
      }
    }
  }

  map_renderable_->finishUpdate( mesh_index_count, bounding_box_ );
  map_grid_renderable_->finishUpdate( grid_index_count, bounding_box_ );
  mesh_ibuf_lock.unlock();
  grid_ibuf_lock.unlock();
}

void MapVisual::updateMapPlane()
{
  const hector_math::Vector3f o = map_->origin().cast<float>();
  const hector_math::Vector2f size_2 = map_->size().cast<float>() / 2;
  const auto gradient_x = static_cast<float>( map_->gradientX() );
  const auto gradient_y = static_cast<float>( map_->gradientY() );
  map_plane_renderable_->clear();
  map_plane_renderable_->begin( map_plane_material_ );
  std::array<Vector3, 4> vecs;
  const float grad_z_x = gradient_x * size_2.x();
  const float grad_z_y = gradient_y * size_2.y();
  vecs[0] = Vector3( o.x() + size_2.x(), o.y() + size_2.y(), o.z() + grad_z_x + grad_z_y );
  vecs[1] = Vector3( o.x() + size_2.x(), o.y() - size_2.y(), o.z() + grad_z_x - grad_z_y );
  vecs[2] = Vector3( o.x() - size_2.x(), o.y() - size_2.y(), o.z() - grad_z_x - grad_z_y );
  vecs[3] = Vector3( o.x() - size_2.x(), o.y() + size_2.y(), o.z() - grad_z_x + grad_z_y );
  map_plane_renderable_->position( vecs[0] );
  map_plane_renderable_->colour( map_plane_color_ );
  map_plane_renderable_->position( vecs[1] );
  map_plane_renderable_->colour( map_plane_color_ );
  map_plane_renderable_->position( vecs[2] );
  map_plane_renderable_->colour( map_plane_color_ );
  map_plane_renderable_->position( vecs[2] );
  map_plane_renderable_->colour( map_plane_color_ );
  map_plane_renderable_->position( vecs[3] );
  map_plane_renderable_->colour( map_plane_color_ );
  map_plane_renderable_->position( vecs[0] );
  map_plane_renderable_->colour( map_plane_color_ );
  map_plane_renderable_->end();

  const float extent_x = size_2.x() * 2.0f;
  const float extent_y = size_2.y() * 2.0f;
  const float cell_size = map_plane_grid_cell_size_;
  const auto rows = static_cast<int>( std::ceil( extent_x / cell_size - 1E-6 ) ) + 1;
  const auto cols = static_cast<int>( std::ceil( extent_y / cell_size - 1E-6 ) ) + 1;
  // Resize vertex buffer if necessary
  if ( const size_t new_vertex_buffer_capacity = bit_ceil( rows * cols );
       new_vertex_buffer_capacity != map_plane_vertex_buffer_capacity_ ) {
    map_plane_vertex_buffer_capacity_ = new_vertex_buffer_capacity;
    HardwareVertexBufferSharedPtr vbuf = HardwareBufferManager::getSingleton().createVertexBuffer(
        map_plane_vertex_data_->vertexDeclaration->getVertexSize( 0 ),
        map_plane_vertex_buffer_capacity_, HardwareBuffer::HBU_DYNAMIC_WRITE_ONLY );
    map_plane_vertex_data_->vertexBufferBinding->setBinding( 0, vbuf );
  }
  HardwareVertexBufferSharedPtr vbuf = map_plane_vertex_data_->vertexBufferBinding->getBuffer( 0 );
  HardwareBufferLockGuard vbuf_lock( vbuf, HardwareBuffer::HBL_DISCARD );
  auto *p_vertex_buffer = static_cast<Real *>( vbuf_lock.pData );

  hector_math::Vector3f start = o;
  start.x() -= size_2.x();
  start.y() -= size_2.y();
  start.z() -= grad_z_x + grad_z_y;
  for ( int col = 0; col < cols; ++col ) {
    for ( int row = 0; row < rows; ++row ) {
      const auto rowf = std::min( row * cell_size, extent_x );
      const auto colf = std::min( col * cell_size, extent_y );
      vbWritePosition( p_vertex_buffer, { start.x() + rowf, start.y() + colf,
                                          start.z() + rowf * gradient_x + colf * gradient_y } );
    }
  }
  map_plane_vertex_data_->vertexCount = rows * cols;

  HardwareBufferLockGuard grid_ibuf_lock =
      map_plane_grid_renderable_->beginUpdate( 2 * 4 * rows * cols );
  auto *p_grid_ib = static_cast<uint32_t *>( grid_ibuf_lock.pData );
  size_t index_count = 0;
  for ( Eigen::Index col = 0; col < cols - 1; ++col ) {
    for ( Eigen::Index row = 0; row < rows - 1; ++row ) {
      // We go over with a grid of 2x2 cells and draw the lines between them
      // a b
      // c d
      const uint32_t a_index = col * rows + row;
      const uint32_t b_index = ( col + 1 ) * rows + row;
      const uint32_t c_index = col * rows + row + 1;
      const uint32_t d_index = ( col + 1 ) * rows + row + 1;
      ibWriteLine( p_grid_ib, index_count, a_index, b_index );
      ibWriteLine( p_grid_ib, index_count, b_index, d_index );
      ibWriteLine( p_grid_ib, index_count, d_index, c_index );
      ibWriteLine( p_grid_ib, index_count, c_index, a_index );
    }
  }

  Ogre::Vector3 min = vecs[2];
  Ogre::Vector3 max = vecs[0];
  // Since size is guaranteed to be positive, only the z component has to be checked and handled.
  if ( max.z < min.z )
    std::swap( min.z, max.z );
  map_plane_renderable_->setBoundingBox( Ogre::AxisAlignedBox( min, max ) );
  map_plane_grid_renderable_->finishUpdate( index_count, Ogre::AxisAlignedBox( min, max ) );
}

void MapVisual::updateIntensityDataBounds()
{
  data_bounds_ = {};
  auto layer = map_->getLayer( color_layer_ );
  if ( layer == nullptr )
    layer = map_->getLayer( height_layer_ );
  if ( layer == nullptr )
    return;
  computeRobustMinAndMax( layer->data(), data_bounds_.min, data_bounds_.max );
}

bool MapVisual::needsUpdate() const { return needs_update_; }

void MapVisual::requestUpdate() { needs_update_ = true; }

} // namespace map_bag_rviz_plugin
