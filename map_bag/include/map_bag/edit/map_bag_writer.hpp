//
// Created by stefan on 07.08.24.
//

#ifndef MAP_BAG_MAP_BAG_WRITER_HPP
#define MAP_BAG_MAP_BAG_WRITER_HPP

#include "map_bag/_internal/map_writer.hpp"
#include "map_bag/events/map_bag_update_provider.hpp"
#include "map_bag/map_bag.hpp"
#include <set>

namespace map_bag
{
struct DerivedLayerParameters;

class MapBagWriter
{
  friend class MapBag;
  explicit MapBagWriter( MapBag::SharedPtr map_bag );

public:
  using UniquePtr = std::unique_ptr<MapBagWriter>;

  ~MapBagWriter();

  MapWriter &getWriterForMap( const Map::SharedPtr &map );
  MapWriter &getWriterForMap( const Map::ConstSharedPtr &map );
  MapWriter &getWriterForMap( const std::string &id );
  const MapWriter &getWriterForMap( const Map::ConstSharedPtr &map ) const;
  const MapWriter &getWriterForMap( const std::string &id ) const;

  std::vector<Map::SharedPtr> maps();
  std::vector<Map::ConstSharedPtr> maps() const;

  //! @returns True if a map with the given ID exists, accounting for maps added or removed in
  //!   this writer scope but not yet committed.
  bool hasMap( const std::string &id ) const;

  /*!
   * Adds the given map to the bag. If the map has no id, a new id is generated.
   * All respective layers for the map are added and can be accessed through the returned writer.
   * @param map The map to add to the map bag.
   * @return A writer for the map that can be used to edit the map.
   */
  MapWriter &addMap( const Map::SharedPtr &map );

  Map::SharedPtr removeMap( const std::string &id );

  void removeMap( const Map::SharedPtr &map );

  /*!
   * Merges @p source into @p target: grows the target to hold the source, folds the source's
   * writable layers into the target (keeping the target's known cells, filling its unknown cells
   * from the source) and removes the source from the bag. The resize and the source's placement are
   * derived from the two maps' origins and sizes; the caller must not resize the target beforehand.
   *
   * The target's resize+data is announced through its normal update notification. The source's
   * removal is announced as a merge instead of a plain deletion, carrying the exact placement and
   * per-cell take-mask so dependents can mirror the merge (e.g. fold their own extra layers from
   * the source) before it is gone.
   *
   * IMPORTANT: After merging, the source map is removed and the target maps' layer data is frozen
   * and can neither be resized nor can any values be written. This is because the merge is
   * announced after the changes, so later changes would make it impossible for dependents to mirror
   * the merge correctly. Other merges or changes to different maps are unaffected. The target map
   * can be merged into or into another map again.
   * @param target The surviving map that absorbs the source.
   * @param source The absorbed map, removed from the bag.
   */
  void mergeMap( const Map::SharedPtr &target, const Map::SharedPtr &source );

  //! Merges by id, resolving both maps in an add-queue-aware way (so a map created in this same
  //! writer scope merges without throwing). See the SharedPtr overload for the merge semantics.
  void mergeMap( const std::string &target_id, const std::string &source_id );

  /*!
   * Merges the source's writable layers into the target at the supplied @p placement using the
   * @p take_from_source mask.
   * This is used, for example, by the ROS subscriber to apply a received merge.
   * The placement can be outside the current target bounds; the target is grown as needed.
   *
   * Otherwise, identical semantics to the other merge overload.
   */
  void mergeMap( const Map::SharedPtr &target, const Map::SharedPtr &source, MapIndex placement,
                 const Grid2D<bool> &take_from_source );

  //! Replays a merge by id, resolving both maps in an add-queue-aware way. See the SharedPtr
  //! overload with placement and mask for the semantics.
  void mergeMap( const std::string &target_id, const std::string &source_id,
                 const MapIndex &placement, const Grid2D<bool> &take_from_source );

  //! Remove all maps from the map bag.
  void clear();

  bool empty() const;

  const MapBag::SharedPtr &mapBag();

  void addLayer( const MapBagLayer::SharedPtr &layer );

  /*!
   * Updates the parameters for a derived layer.
   * @param name The layer to pass the updated parameters to.
   * @param parameters The parameters for the derived layer. Make sure this is the expected type for the layer!
   */
  void updateDerivedLayerParameters( const std::string &name,
                                     const DerivedLayerParameters &parameters );

private:
  //! Find a map queued for addition in this writer by id, or maps_to_add_.end() if none.
  std::set<Map::SharedPtr>::const_iterator findInAddQueue( const std::string &id ) const;
  bool inAddQueue( const std::string &id ) const;
  bool inRemoveQueue( const std::string &id ) const;

  //! Resolve a map by id, accounting for maps added in this writer scope but not yet committed.
  //! @throws std::out_of_range if no such map exists in the bag or the add-queue.
  Map::SharedPtr resolveMap( const std::string &id ) const;

  //! True if @p map is absorbed by a recorded merge in this scope; its removal is conveyed by the
  //! merge notification, not a plain deletion.
  bool isMergeSource( const Map::SharedPtr &map ) const;

  //! Grows @p target_writer so the source footprint fits and updates all other relevant merges.
  void growTargetForMerge( MapWriter &target_writer, const Map::SharedPtr &target,
                           const MapWriter &source_writer, MapIndex &placement );

  //! A recorded 1:1 merge: the source folded into the target at @ref placement, taking the source's
  //! value where @ref take_from_source is set. The destructor announces these verbatim so
  //! dependents fold identically.
  struct PendingMerge {
    Map::SharedPtr target;
    Map::SharedPtr source;
    MapIndex placement;
    Grid2D<bool> take_from_source;
  };

  std::unique_lock<std::mutex> lock_;
  MapBag::SharedPtr map_bag_;
  std::unordered_map<Map *, MapWriter::UniquePtr> writers_;
  std::set<Map::SharedPtr> maps_to_add_;
  std::set<Map::SharedPtr> maps_to_remove_;
  //! Recorded merges in call order, so chained merges replay in dependency order on subscribers.
  std::vector<PendingMerge> merges_;
};
} // namespace map_bag

#endif // MAP_BAG_MAP_BAG_WRITER_HPP
