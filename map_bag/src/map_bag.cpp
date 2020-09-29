//
// Created by stefan on 24.04.24.
//

#include "map_bag/map_bag.hpp"
#include "map_bag/edit/map_bag_writer.hpp"
#include <hector_math/helpers/eigen.h>

namespace map_bag
{

MapBag::MapBag( double resolution, std::string frame )
    : frame_( std::move( frame ) ), resolution_( resolution )
{
}

MapBag::MapBag( double resolution, const hector_math::Vector2<Eigen::Index> &initial_size,
                const hector_math::Vector3d &origin, std::string frame )
    : frame_( std::move( frame ) ), resolution_( resolution )
{
  auto entry = std::make_shared<Map>(
      hector_math::GridMap<float>::Constant( initial_size.x(), initial_size.y(), UnknownValue ),
      origin, resolution, frame_, 0, 0 );
  entry->_setId( GenerateMapId() );
  addMap( entry );
}

float MapBag::getElevationAt( const MapBagIndex &index ) const
{
  return maps_.at( index.map_id )->getElevationAt( index.index );
}

float MapBag::getElevationAt( const hector_math::Vector3d &location ) const
{
  const auto &map = getMapAt( location );
  if ( map == nullptr )
    return UnknownValue;
  return map->getElevationAt( hector_math::Vector2d( location.template topRows<2>() ) );
}

float MapBag::interpolateElevationAt( const MapBagRealIndex &index, InterpolationMethod method ) const
{
  return maps_.at( index.map_id )->interpolateElevationAt( index.index, method );
}

float MapBag::interpolateElevationAt( const hector_math::Vector3d &location,
                                      InterpolationMethod method ) const
{
  const auto &map = getMapAt( location );
  if ( map == nullptr )
    return UnknownValue;
  return map->interpolateElevationAt( hector_math::Vector2d( location.template topRows<2>() ),
                                      method );
}

SubMap::ConstSharedPtr MapBag::getSubMap( const hector_math::Vector3d &location, Eigen::Index rows,
                                          Eigen::Index cols, const std::string &layer ) const
{
  const auto &map = getMapAt( location );
  if ( map == nullptr )
    return nullptr;

  return map->getSubMap( location.topRows<2>(), rows, cols, layer );
}

std::vector<std::string> MapBag::getLayerNames() const
{
  std::vector<std::string> result;
  result.reserve( layers_.size() + 1 );
  result.emplace_back( "elevation" );
  std::transform( layers_.begin(), layers_.end(), std::back_inserter( result ),
                  []( const auto &layer ) { return layer->name(); } );
  return result;
}

void MapBag::addLayer( const MapBagLayer::SharedPtr &layer )
{
  std::unique_lock lock( write_mutex_ );
  std::unique_lock data_lock( data_mutex_ );
  int map_rf =
      maps_.empty() ? layer->resolutionFactor() : maps_.begin()->second->maxResolutionFactor();
  addLayerWithoutLock( layer );
  if ( map_rf >= layer->resolutionFactor() )
    return; // No need to update existing maps
  // Adding a layer with a higher resolution factor may require resizing existing maps to ensure
  // that the base layer is a multiple of the new layer's resolution factor.
  std::vector<map_bag::MapUpdateInformation> updates;
  updates.reserve( maps_.size() );
  for ( const auto &[_, map] : maps_ ) {
    map_bag::MapUpdateInformation info;
    info.map = map;
    map->_finishUpdate( info );
    updates.push_back( std::move( info ) );
  }
  data_lock.unlock();
  lock.unlock();
  // Notify after releasing the locks so subscriber callbacks may re-lock the map (deferred-notify
  // design, mirroring MapBagWriter).
  for ( const auto &info : updates ) info.map->_notifyLayerUpdateListeners( info );
}

bool MapBag::hasLayer( const std::string &name ) const
{
  if ( name == "elevation" )
    return true;
  return std::find_if( layers_.begin(), layers_.end(), [&name]( const auto &layer ) {
           return layer->name() == name;
         } ) != layers_.end();
}

bool MapBag::getIndexAt( const hector_math::Vector3d &location, MapBagIndex &index ) const
{
  const auto &map = getMapAt( location );
  if ( map == nullptr )
    return false;
  index.map_id = map->id();
  return map->getIndexAt( hector_math::Vector2d( location.template topRows<2>() ), index.index );
}

bool MapBag::getIndexAt( const hector_math::Vector3d &location, MapBagRealIndex &index ) const
{
  const auto &map = getMapAt( location );
  if ( map == nullptr )
    return false;
  index.map_id = map->id();
  return map->getIndexAt( hector_math::Vector2d( location.template topRows<2>() ), index.index );
}

hector_math::Vector2d MapBag::get2DLocationForIndex( const MapBagIndex &index ) const
{
  return maps_.at( index.map_id )->get2DLocationForIndex( index.index );
}

Map::SharedPtr MapBag::getMap( const std::string &id ) { return maps_.at( id ); }

Map::ConstSharedPtr MapBag::getMap( const std::string &id ) const { return maps_.at( id ); }

bool MapBag::hasMapAt( const hector_math::Vector3d &location ) const
{
  return getMapAt( location ) != nullptr;
}

Map::SharedPtr MapBag::getMapAt( const hector_math::Vector3d &location )
{
  // Avoid having to reimplement this method for the non-const version
  return std::const_pointer_cast<Map>( static_cast<const MapBag *>( this )->getMapAt( location ) );
}

Map::ConstSharedPtr MapBag::getMapAt( const hector_math::Vector3d &location ) const
{
  if ( !std::isfinite( location.x() ) || !std::isfinite( location.y() ) ||
       !std::isfinite( location.z() ) )
    return nullptr;
  for ( const auto &[_, map] : maps_ ) {
    hector_math::Vector2d diff = location.topRows<2>() - map->origin2D();
    const hector_math::Vector2d map_size = map->size();
    diff = diff.array().abs().matrix() - map->size() / 2;
    if ( diff.x() > 0 || diff.y() > 0 )
      continue; // Outside map bounds
    if ( std::abs( map->getPlaneZAt( location.topRows<2>() ) - location.z() ) > 5.0 )
      continue; // Too far away in z direction
    return map;
  }
  return nullptr;
}

Map::SharedPtr MapBag::getClosestMap( const hector_math::Vector3d &location )
{
  bool ignore = false;
  return getClosestMap( location, ignore );
}

Map::ConstSharedPtr MapBag::getClosestMap( const hector_math::Vector3d &location ) const
{
  bool ignore = false;
  return getClosestMap( location, ignore );
}

Map::SharedPtr MapBag::getClosestMap( const hector_math::Vector3d &location, bool &contained )
{
  // Avoid having to reimplement this method for the non-const version
  return std::const_pointer_cast<Map>(
      static_cast<const MapBag *>( this )->getClosestMap( location, contained ) );
}

Map::ConstSharedPtr MapBag::getClosestMap( const hector_math::Vector3d &location, bool &contained ) const
{
  if ( !std::isfinite( location.x() ) || !std::isfinite( location.y() ) ||
       !std::isfinite( location.z() ) )
    return nullptr;
  Map::ConstSharedPtr best_map = nullptr;
  double distance = std::numeric_limits<double>::max();
  for ( const auto &[_, map] : maps_ ) {
    hector_math::Vector2d diff = location.topRows<2>() - map->origin2D();
    diff = diff.array().abs().matrix() - map->size() / 2;
    diff = diff.array().max( 0 ).matrix(); // If within elevation, set to 0
    contained |= diff.x() == 0 && diff.y() == 0;
    double d =
        location.z() - map->origin().z() - map->gradientX() * diff.x() - map->gradientY() * diff.y();
    d = d * d + diff.squaredNorm();
    if ( d < distance ) {
      best_map = map;
      distance = d;
    }
  }
  return best_map;
}

void MapBag::addMap( const Map::SharedPtr &map )
{
  assert( map->frame() == frame_ && "MapBag and added maps should have the same frame!" );
  assert( std::abs( map->resolution() - resolution() ) < 1E-6 &&
          "MapBag and added maps should have the same resolution!" );
  assert( !map->id().empty() && "Map ID must not be empty!" );
  assert( maps_.find( map->id() ) == maps_.end() && "Map with the same ID already exists!" );

  auto [_, added] = maps_.try_emplace( map->id(), map );
  if ( !added )
    return;

  for ( const auto &layer_provider : layers_ ) {
    if ( !map->hasLayer( layer_provider->name() ) ) {
      // Ensure map has all layers
      map->_addLayer( layer_provider->createLayer( map ) );
    }
  }
}

void MapBag::removeMap( const Map::SharedPtr &map ) { maps_.erase( map->id() ); }

void MapBag::addLayerWithoutLock( const MapBagLayer::SharedPtr &layer )
{
  layers_.push_back( layer );
  for ( const auto &[_, map] : maps_ ) { map->_addLayer( layer->createLayer( map ) ); }
}

std::shared_lock<std::shared_mutex> MapBag::lockForRead() const
{
  return std::shared_lock<std::shared_mutex>( data_mutex_ );
}

MapBagWriter::UniquePtr MapBag::lockForWrite()
{
  return std::unique_ptr<MapBagWriter>(
      new MapBagWriter( std::dynamic_pointer_cast<MapBag>( shared_from_this() ) ) );
}

Eigen::AlignedBox3d MapBag::boundingBox() const
{
  Eigen::AlignedBox3d result;
  for ( const auto &[_, map] : maps_ ) { result.extend( map->boundingBox() ); }
  return result;
}

size_t MapBag::getMemoryUsage() const
{
  size_t memory_usage = sizeof( *this );
  for ( const auto &layer : layers_ ) {
    memory_usage += sizeof( MapBagLayer::SharedPtr ) + layer->getMemoryUsage();
  }
  for ( const auto &[_, map] : maps_ ) {
    memory_usage += sizeof( MapContainer::value_type ) + map->getMemoryUsage();
  }
  return memory_usage;
}

} // namespace map_bag
