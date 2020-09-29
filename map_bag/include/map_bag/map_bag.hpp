//
// Created by stefan on 09.03.21.
//

#ifndef MAP_BAG_MAP_BAG_HPP
#define MAP_BAG_MAP_BAG_HPP

#include "map_bag/_internal/exceptions.hpp"
#include "map_bag/_internal/heightmap_interface.hpp"
#include "map_bag/events/map_bag_update_provider.hpp"
#include "map_bag/heightmap_functions.hpp"
#include "map_bag/layers/map_layer.hpp"
#include "map_bag/map.hpp"
#include "map_bag/math/index.hpp"
#include <hector_math/types.h>
#include <memory>
#include <vector>

namespace map_bag
{
class MapBagWriter;

/*!
 * Represents the world using one or multiple overlapping layers.
 * Unknown fields are initialized with quiet NAN values.
 */
class MapBag : public MapBagUpdateProvider
{
  using Base = MapBagUpdateProvider;
  using MapContainer = std::unordered_map<map_id_t, Map::SharedPtr>;

public:
  MAP_BAG_PTR_DEFINITIONS( MapBag );
  using iterator = MapContainer::iterator;
  using const_iterator = MapContainer::const_iterator;

  /*!
   * Creates an empty MapBag object with the given resolution and no layers.
   *
   * @param resolution The resolution of the layers. This is the edge length of the individual cells.
   */
  explicit MapBag( double resolution, std::string frame = Map::DEFAULT_FRAME );

  /*!
   * Creates a MapBag object with the given resolution initialized with a single elevation centered at origin
   * with the size given by initial_size.
   *
   * @b Example:
   * A elevation with resolution 0.025 (2.5cm) and an initial size of (200, 200) at (2, 1, 0) will span at least from
   * (-0.5m, -1.5m) to (4.5m, 3.5m) and have a size of 5.0m x 5.0m (200 * 0.025m/cell).
   *
   * @param resolution The resolution of the elevation. This is the edge length of the individual cells.
   * @param initial_size The initial size of the elevation.
   * @param origin The position of the center of the elevation.
   */
  MapBag( double resolution, const hector_math::Vector2<Eigen::Index> &initial_size,
          const hector_math::Vector3d &origin = hector_math::Vector3d::Zero(),
          std::string frame = Map::DEFAULT_FRAME );

  //! The resolution of the maps in the bag in meters.
  //! Layers may have a lower resolution (bigger value), never higher.
  //! Example: A map bag with a resolution of 0.05m may have layers with 0.2m resolution but not 0.01m.
  double resolution() const { return resolution_; }

  //! The frame of the maps in the bag. All maps have to be in the same frame.
  std::string frame() const { return frame_; }

  float getElevationAt( const MapBagIndex &index ) const;

  float getElevationAt( const hector_math::Vector3d &location ) const;

  float interpolateElevationAt( const MapBagRealIndex &index,
                                InterpolationMethod method = InterpolationMethod::Bilinear ) const;

  float interpolateElevationAt( const hector_math::Vector3d &location,
                                InterpolationMethod method = InterpolationMethod::Bilinear ) const;

  /*!
   * Retrieves the elevation at the given location with the given (x, y) size.
   * @param location The location where the map is requested. The closest map is retrieved, the location is projected
   *   orthogonally onto the map and a sub-map centered at the projected point is retrieved.
   * @param rows The size in x direction of the sub-map in cells. This is the overall size which means the
   *   resulting elevation will span from (p.x - s.x/2, p.y - s.y/2) to (p.x + s.x/2, p.y + s.y/2)
   * @param cols The size in y direction of the sub-elevation in cells.
   * @return The sub-map at the given location with the given (x, y) size or a nullptr if there's no elevation for the
   *   given location.
   */
  SubMap::ConstSharedPtr getSubMap( const hector_math::Vector3d &location, Eigen::Index rows,
                                    Eigen::Index cols, const std::string &layer = "elevation" ) const;

  std::vector<std::string> getLayerNames() const;

  bool hasLayer( const std::string &name ) const;

  void addLayer( const MapBagLayer::SharedPtr &layer );

  bool getIndexAt( const hector_math::Vector3d &location, MapBagIndex &index ) const;

  bool getIndexAt( const hector_math::Vector3d &location, MapBagRealIndex &index ) const;

  hector_math::Vector2d get2DLocationForIndex( const MapBagIndex &index ) const;

  bool empty() const { return maps_.empty(); }

  size_t size() const { return maps_.size(); }

  //! @returns The map with the given ID.
  //! @throws std::out_of_range if no map with the given ID exists.
  Map::SharedPtr getMap( const map_id_t &id );
  Map::ConstSharedPtr getMap( const map_id_t &id ) const;

  //! @returns True if a map with the given ID exists.
  bool hasMap( const map_id_t &id ) const { return maps_.find( id ) != maps_.end(); }

  bool hasMapAt( const hector_math::Vector3d &location ) const;

  /*!
   * Retrieves the sub-map at the given position.
   * @param location The position where the map is requested. The closest map is retrieved.
   * @return The sub-map at the given location or a nullptr if there's no map for the given location.
   */
  Map::SharedPtr getMapAt( const hector_math::Vector3d &location );
  Map::ConstSharedPtr getMapAt( const hector_math::Vector3d &location ) const;

  Map::SharedPtr getClosestMap( const hector_math::Vector3d &location );
  Map::ConstSharedPtr getClosestMap( const hector_math::Vector3d &location ) const;

  Map::SharedPtr getClosestMap( const hector_math::Vector3d &location, bool &contained );
  Map::ConstSharedPtr getClosestMap( const hector_math::Vector3d &location, bool &contained ) const;

  map_bag::clock::time_point timestamp() const
  {
    // Get the newest timestamp of all maps
    map_bag::clock::time_point result;
    for ( const auto &[_, map] : maps_ ) {
      if ( map->timestamp() > result )
        result = map->timestamp();
    }
    return result;
  }

  // iterator functions
  iterator begin() noexcept { return maps_.begin(); }

  const_iterator begin() const noexcept { return maps_.begin(); }

  const_iterator cbegin() const noexcept { return maps_.cbegin(); }

  iterator end() noexcept { return maps_.end(); }

  const_iterator end() const noexcept { return maps_.end(); }

  const_iterator cend() const noexcept { return maps_.cend(); }

  //! Lock the MapBag for reading. Multiple readers can lock the MapBag at the same time.
  [[nodiscard]] std::shared_lock<std::shared_mutex> lockForRead() const;

  /*!
   * Lock the MapBag for writing. Only one writer can lock the MapBag at a time.
   * @return A writer that can be used to edit the content of this bag.
   */
  [[nodiscard]] std::unique_ptr<MapBagWriter> lockForWrite();

  //! Get the bounding box of the MapBag.
  //! This bounding box encloses all maps contained in the MapBag.
  Eigen::AlignedBox3d boundingBox() const;

  //! Returns the approximate memory usage of the MapBag in bytes.
  //! Note that this is only an approximation and may not include all overhead.
  size_t getMemoryUsage() const;

private:
  void addMap( const Map::SharedPtr &map );
  void removeMap( const Map::SharedPtr &map );

  void addLayerWithoutLock( const MapBagLayer::SharedPtr &layer );

  class HeightMapRefSubmapWrapper;
  std::vector<MapBagLayer::SharedPtr> layers_;
  MapContainer maps_;
  //! When writing, you always have to **first** acquire the write_mutex_, then the
  //! data_mutex_ when actually applying the changes.
  mutable std::shared_mutex data_mutex_;
  std::mutex write_mutex_;
  std::string frame_;
  double resolution_;

  friend class MapBagWriter;
};
} // namespace map_bag

#include "map_bag/edit/map_bag_writer.hpp"

#endif // MAP_BAG_MAP_BAG_HPP
