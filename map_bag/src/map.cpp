//
// Created by stefan on 24.04.24.
//

#include "map_bag/map.hpp"
#include "map_bag/_internal/map_writer.hpp"
#include "map_bag/layers/derived_layer.hpp"
#include "map_bag/layers/derived_layer_interface.hpp"
#include "map_bag/math/index.hpp"
#include <hector_math/helpers/eigen.h>
#include <map>
#include <numeric>
#include <set>

namespace map_bag
{

SubMap::SubMap( std::shared_ptr<const Map> entry, hector_math::BlockIndices block, std::string layer )
    : map_( std::move( entry ) ), block_( block ), layer_( std::move( layer ) )
{
  assert( block_.x0 < map_->rows() );
  assert( block_.y0 < map_->cols() );
  double x_offset = ( block_.x0 + block_.rows / 2.f - map_->rows() / 2.f ) * map_->resolution();
  double y_offset = ( block_.y0 + block_.cols / 2.f - map_->cols() / 2.f ) * map_->resolution();
  origin_ = hector_math::Vector3d( map_->origin().x() + x_offset, map_->origin().y() + y_offset,
                                   map_->origin().z() + x_offset * map_->gradientX() +
                                       y_offset * map_->gradientY() );
}

Eigen::Ref<const hector_math::GridMap<float>> SubMap::data() const
{
  MapLayer::SharedPtr layer = map_->getLayer( layer_ );
  if ( 0 <= block_.x0 && block_.x0 + block_.rows <= map_->rows() && 0 <= block_.y0 &&
       block_.y0 + block_.cols <= map_->cols() )
    return layer->data().block( block_.x0, block_.y0, block_.rows, block_.cols );
  Eigen::Index row_start = std::max<Eigen::Index>( block_.x0, 0 );
  Eigen::Index col_start = std::max<Eigen::Index>( block_.y0, 0 );
  Eigen::Index row_offset = std::max<Eigen::Index>( 0, -block_.x0 );
  Eigen::Index col_offset = std::max<Eigen::Index>( 0, -block_.y0 );
  Eigen::Index rows = std::min( block_.rows, map_->rows() - row_start ) - row_offset;
  Eigen::Index cols = std::min( block_.cols, map_->cols() - col_start ) - col_offset;
  return hector_math::eigen::wrapWithConstant(
      layer->data().block( row_start, col_start, rows, cols ), UnknownValue, block_.rows,
      block_.cols, row_offset, col_offset );
}

const hector_math::Vector3d &SubMap::origin() const { return origin_; }

hector_math::Vector2d SubMap::origin2D() const { return origin_.topRows<2>(); }

std::string SubMap::frame() const { return map_->frame(); }

double SubMap::resolution() const { return map_->resolution(); }

std::shared_ptr<const Map> SubMap::map() const { return map_; }

const std::string &SubMap::layerName() const { return layer_; }

Map::Map( Eigen::Index rows, Eigen::Index cols, const hector_math::Vector3d &origin,
          double resolution, std::string frame, double gradient_x, double gradient_y )
    : Map( hector_math::GridMap<float>::Constant( rows, cols, UnknownValue ), origin, resolution,
           std::move( frame ), gradient_x, gradient_y )
{
}

Map::Map( const hector_math::GridMap<float> &map, const hector_math::Vector3d &origin,
          double resolution, std::string frame, double gradient_x, double gradient_y )
    : layers_(), frame_( std::move( frame ) ), resolution_( resolution )
{
  info_ = { origin, gradient_x, gradient_y };
  info_.origin.topRows<2>() = math::snapBlockOriginToCellGrid( info_.origin.topRows<2>(),
                                                               map.rows(), map.cols(), resolution );
  info_backbuffer_ = info_;
  elevation_ = std::make_shared<WritableMapLayer>( this, "elevation", map, UnknownValue );
  _addLayer( elevation_ );
  bounding_box_.setNull();
}

void Map::_setId( std::string value ) { id_ = std::move( value ); }

bool Map::getIndexAt( const hector_math::Vector2d &location, MapIndex &index ) const
{
  const Eigen::Index rows = elevation_->rows();
  const Eigen::Index cols = elevation_->cols();
  math::coordinateToIndex( info_.origin.topRows<2>(), rows, cols, location, index.row, index.col,
                           resolution_ );
  return 0 <= index.row && 0 <= index.col && index.row < rows && index.col < cols;
}

bool Map::getIndexAt( const hector_math::Vector2d &location, MapRealIndex &index ) const
{
  const Eigen::Index rows = elevation_->rows();
  const Eigen::Index cols = elevation_->cols();
  math::coordinateToIndex( info_.origin.topRows<2>(), rows, cols, location, index.row, index.col,
                           resolution_ );
  return 0 <= index.row && 0 <= index.col && index.row < rows && index.col < cols;
}

hector_math::Vector2d Map::get2DLocationForIndex( const MapIndex &index ) const
{
  return math::indexToCoordinate( info_.origin.topRows<2>(), elevation_->rows(), elevation_->cols(),
                                  index.row, index.col, resolution_ );
}

float Map::getElevationAt( const hector_math::Vector2<double> &location ) const
{
  return elevation_->getValueAt( location );
}

float Map::getElevationAt( const MapIndex &index ) const { return elevation_->getValueAt( index ); }

float Map::interpolateElevationAt( const hector_math::Vector2<double> &location,
                                   InterpolationMethod method ) const
{
  return elevation_->interpolateValueAt( location, method );
}

float Map::interpolateElevationAt( const MapRealIndex &index, InterpolationMethod method ) const
{
  return elevation_->interpolateValueAt( index, method );
}

void Map::resizeMap( Eigen::Index new_rows, Eigen::Index new_cols, Eigen::Index x_offset,
                     Eigen::Index y_offset )
{
  Eigen::Index row_shift = new_rows - elevation_->back_buffer_.rows();
  Eigen::Index col_shift = new_cols - elevation_->back_buffer_.cols();
  // Shift origin backbuffer
  hector_math::Vector2d origin_offset( ( double( row_shift ) / 2.0 - x_offset ) * resolution(),
                                       ( double( col_shift ) / 2.0 - y_offset ) * resolution() );
  info_backbuffer_.origin.topRows<2>() += origin_offset;
  info_backbuffer_.origin.z() += info_backbuffer_.gradient_x * origin_offset.x() +
                                 info_backbuffer_.gradient_y * origin_offset.y();

  // Resize layers
  for ( const auto &[_, layer] : layers_ ) {
    const int rf = layer->resolutionFactor();
    if ( rf == 1 ) {
      layer->_resize( new_rows, new_cols, x_offset, y_offset );
    } else {
      auto [layer_rows, layer_cols] =
          math::scaleMapSize( new_rows, new_cols, resolution_, resolution_ * rf );
      layer->_resize( layer_rows, layer_cols, x_offset / rf, y_offset / rf );
    }
  }
}

void Map::_addLayer( const LayerBase::SharedPtr &layer )
{
  if ( layer == nullptr )
    return;
  if ( layer->map() != this )
    throw std::invalid_argument( "Layer was not created for this map." );
  if ( layers_.find( layer->name() ) != layers_.end() )
    throw std::range_error( "Layer with name '" + layer->name() + "' already exists." );
  // The initial update() below resolves the dependencies by name, so a missing dependency has to
  // be reported before the map is modified. Otherwise the layer dereferences the null layer
  // pointer it looked up.
  if ( layer->isDerived() ) {
    const auto *derived_layer = dynamic_cast<const DerivedLayerInterface *>( layer.get() );
    assert( derived_layer != nullptr );
    for ( const std::string &dependency : derived_layer->dependencies() ) {
      if ( !hasLayer( dependency ) )
        throw std::range_error( "Layer '" + layer->name() + "' depends on layer '" + dependency +
                                "', which does not exist in this map." );
    }
  }

  // If this layer has a resolution factor > 1 and base dimensions aren't aligned,
  // pad both front and back buffers of existing layers immediately.
  const int new_rf = layer->resolutionFactor();
  if ( new_rf > 1 ) {
    const Eigen::Index base_rows = rows();
    const Eigen::Index base_cols = cols();
    Eigen::Index row_pad = base_rows % new_rf == 0 ? 0 : new_rf - base_rows % new_rf;
    Eigen::Index col_pad = base_cols % new_rf == 0 ? 0 : new_rf - base_cols % new_rf;
    if ( row_pad != 0 || col_pad != 0 ) {
      Eigen::Index new_rows = base_rows + row_pad;
      Eigen::Index new_cols = base_cols + col_pad;
      // Resize backbuffers
      resizeMap( new_rows, new_cols, row_pad / 2, col_pad / 2 );
    }
  }

  const std::string &name = layer->name();
  layers_.try_emplace( name, layer );
  max_resolution_factor_ = std::max( max_resolution_factor_, layer->resolutionFactor() );

  if ( !layer->isDerived() )
    return;
  auto *derived = dynamic_cast<DerivedLayerInterface *>( layer.get() );
  assert( derived != nullptr );
  hector_math::BlockIndices map_block{ 0, 0, layer->rows(), layer->cols() };
  map_block = derived->update( map_block );
  layer->_finishUpdate( map_block );
}

bool Map::hasLayer( const std::string &name ) const
{
  return layers_.find( name ) != layers_.end();
}

LayerBase::SharedPtr Map::getLayerBase( const std::string &name ) const
{
  auto it = layers_.find( name );
  if ( it == layers_.end() )
    return nullptr;
  return it->second;
}

Eigen::AlignedBox3d Map::boundingBox() const
{
  std::lock_guard lock( bounding_box_mutex_ );
  // Return cached bounding box if available. The cached bounding box is reset on map updates.
  if ( !bounding_box_.isNull() )
    return bounding_box_;
  Eigen::Vector3d min = info_.origin;
  Eigen::Vector3d max = info_.origin;
  min.topRows<2>() -= size() / 2;
  max.topRows<2>() += size() / 2;
  const auto &map = elevation_->data();
  const Eigen::Index rows = map.rows();
  const Eigen::Index cols = map.cols();
  for ( Eigen::Index col = 0; col < cols; ++col ) {
    for ( Eigen::Index row = 0; row < rows; ++row ) {
      float elevation = map( row, col );
      if ( IsUnknownValue( elevation ) )
        continue;
      min.z() = std::min<double>( min.z(), elevation );
      max.z() = std::max<double>( max.z(), elevation );
    }
  }
  bounding_box_ = Eigen::AlignedBox3d( min, max );
  return bounding_box_;
}

SubMap::ConstSharedPtr Map::getSubMap( const hector_math::Vector2d &location, Eigen::Index rows,
                                       Eigen::Index cols, const std::string &layer ) const
{
  assert( hasLayer( layer ) );
  hector_math::BlockIndices block = math::blockCoordinatesToIndices(
      origin2D(), this->rows(), this->cols(), location, rows, cols, resolution() );
  Eigen::Index row = block.x0;
  Eigen::Index col = block.y0;
  // Return nullptr if no overlap at all
  if ( row + rows <= 0 || col + cols <= 0 || row >= this->rows() || col >= this->cols() )
    return nullptr;
  return std::make_shared<SubMap>( std::static_pointer_cast<const Map>( shared_from_this() ), block,
                                   layer );
}

namespace
{
const std::set<std::string> *dependenciesOf( const LayerBase::SharedPtr &layer )
{
  if ( !layer->isDerived() )
    return nullptr;
  return &dynamic_cast<DerivedLayerInterface *>( layer.get() )->dependencies();
}

// Returns the seed updates plus every derived layer that transitively depends on
// a seed, ordered so each layer follows all of its dependencies.
// Among independent layers the order is by name for determinism.
std::vector<MapLayerUpdateInformation>
buildDependencyOrderedQueue( const std::vector<MapLayerUpdateInformation> &seeds,
                             const Map::LayerMap &layers )
{
  // Collect affected layers: seeds plus their transitive derived dependents.
  std::map<std::string, MapLayerUpdateInformation> affected;
  std::vector<std::string> worklist;
  for ( const auto &seed : seeds ) {
    if ( affected.emplace( seed.layer->name(), seed ).second )
      worklist.push_back( seed.layer->name() );
  }
  while ( !worklist.empty() ) {
    const std::string name = std::move( worklist.back() );
    worklist.pop_back();
    for ( const auto &[key, layer] : layers ) {
      if ( affected.count( key ) )
        continue;
      const auto *deps = dependenciesOf( layer );
      if ( deps != nullptr && deps->count( name ) ) {
        affected.emplace( key, MapLayerUpdateInformation{ layer, {} } );
        worklist.push_back( key );
      }
    }
  }

  // Kahn's algorithm over the affected sub-graph (edges: dependency -> dependent).
  std::map<std::string, int> in_degree;
  for ( const auto &[name, info] : affected ) {
    int degree = 0;
    if ( const auto *deps = dependenciesOf( info.layer ) ) {
      for ( const auto &dep : *deps ) degree += static_cast<int>( affected.count( dep ) );
    }
    in_degree.emplace( name, degree );
  }
  std::set<std::string> ready; // sorted -> deterministic tie-breaking by name
  for ( const auto &[name, degree] : in_degree ) {
    if ( degree == 0 )
      ready.insert( name );
  }

  std::vector<MapLayerUpdateInformation> queue;
  queue.reserve( affected.size() );
  while ( !ready.empty() ) {
    const std::string name = *ready.begin();
    ready.erase( ready.begin() );
    queue.push_back( affected.at( name ) );
    // Releasing this layer lowers the in-degree of every dependent.
    for ( const auto &[other, info] : affected ) {
      const auto *deps = dependenciesOf( info.layer );
      if ( deps != nullptr && deps->count( name ) && --in_degree[other] == 0 )
        ready.insert( other );
    }
  }
  assert( queue.size() == affected.size() && "Cyclic layer dependencies detected" );
  return queue;
}
} // namespace

void Map::_finishUpdate( UpdateInformation &update_information )
{
  // Build dependency queue
  map_bag::clock::time_point timestamp = map_bag::clock::now();
  info_ = info_backbuffer_;
  transitions_ = transitions_backbuffer_;
  std::vector<MapLayerUpdateInformation> seeds;
  if ( elevation_->back_buffer_.rows() != elevation_->data_.rows() ||
       elevation_->back_buffer_.cols() != elevation_->data_.cols() ) {
    // Map was resized, all layers need a full update
    seeds.reserve( layers_.size() );
    for ( const auto &[_, layer] : layers_ ) {
      seeds.push_back( { layer, { 0, 0, layer->rows(), layer->cols() } } );
    }
  } else {
    seeds = update_information.layer_updates;
  }
  std::vector<MapLayerUpdateInformation> queue = buildDependencyOrderedQueue( seeds, layers_ );

  for ( size_t i = 0; i < queue.size(); ++i ) {
    auto &update = queue[i];
    update.layer->last_update_time_ = timestamp;
    if ( update.layer->isDerived() ) {
      auto *derived = dynamic_cast<DerivedLayerInterface *>( update.layer.get() );
      assert( derived != nullptr );
      // Determine updated block in dependencies
      const auto &deps = derived->dependencies();
      // Parameter changes mark the updated block in the update information, we extend this
      // with the changed areas in the dependencies. Blocks are scaled between resolution
      // factors when dependencies have different resolutions than the target layer.
      const int target_rf = update.layer->resolutionFactor();
      hector_math::BlockIndices updated_block =
          std::accumulate( queue.begin(), queue.begin() + static_cast<std::ptrdiff_t>( i ),
                           update.updated_block, [&]( auto block, auto &item ) {
                             if ( deps.find( item.layer->name() ) == deps.end() )
                               return block;
                             hector_math::BlockIndices scaled_block = math::scaleBlockToResolution(
                                 item.updated_block, item.layer->resolutionFactor(), target_rf,
                                 update.layer->rows(), update.layer->cols() );
                             block.includeInPlace( scaled_block );
                             return block;
                           } );
      update.updated_block = derived->update( updated_block );
    }
    update.layer->_finishUpdate( update.updated_block );
  }
  timestamp_ = timestamp;
  update_information.layer_updates = queue;

  std::lock_guard lock( bounding_box_mutex_ );
  bounding_box_.setNull();
}

void Map::_notifyLayerUpdateListeners( const UpdateInformation &update_information )
{
  for ( const auto &update : update_information.layer_updates ) {
    update.layer->_notifyUpdate( update.updated_block );
  }
}

int Map::maxResolutionFactor() const { return max_resolution_factor_; }

size_t Map::getMemoryUsage() const
{
  size_t memory_usage = sizeof( Map ) + frame_.capacity();
  for ( const auto &[_, layer] : layers_ ) {
    memory_usage += sizeof( LayerMap::value_type ) + layer->getMemoryUsage();
  }
  return memory_usage;
}
} // namespace map_bag
