//
// Created by stefan on 24.04.24.
//

#ifndef MAP_BAG_MAP_HPP
#define MAP_BAG_MAP_HPP

#include "map_bag/events/map_update_provider.hpp"
#include "map_bag/layers/writable_layer.hpp"
#include "map_bag/map_transition.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <map>
#include <memory>

namespace map_bag
{
class MapWriter;
class Map;
template<typename T>
class DataLayer;
template<typename T>
class WritableDataLayer;

class SubMap
{
public:
  MAP_BAG_PTR_DEFINITIONS( SubMap );
  SubMap( std::shared_ptr<const Map> entry, hector_math::BlockIndices block, std::string layer );

  Eigen::Ref<const hector_math::GridMap<float>> data() const;

  const hector_math::Vector3d &origin() const;

  hector_math::Vector2d origin2D() const;

  std::string frame() const;

  double resolution() const;

  std::shared_ptr<const Map> map() const;

  const std::string &layerName() const;

private:
  hector_math::Vector3d origin_;
  std::shared_ptr<const Map> map_;
  hector_math::BlockIndices block_;
  std::string layer_;
};

class Map final : public MapUpdateProvider
{
public:
  MAP_BAG_PTR_DEFINITIONS( Map );
  static constexpr const char *DEFAULT_FRAME = "map";
  using LayerMap = std::unordered_map<std::string, LayerBase::SharedPtr>;

  /**
   * @brief Constructs a Map object with the specified parameters.
   *
   * @param origin The origin of the map.
   * @param rows The number of rows in the elevation layer.
   * @param cols The number of columns in the elevation layer.
   * @param resolution The resolution of the map.
   * @param frame The frame of the map.
   * @param gradient_x The z-derivative in the x-direction.
   * @param gradient_y The z-derivative in the y-direction.
   */
  Map( Eigen::Index rows, Eigen::Index cols, const hector_math::Vector3d &origin, double resolution,
       std::string frame = Map::DEFAULT_FRAME, double gradient_x = 0, double gradient_y = 0 );

  Map( const hector_math::GridMap<float> &map, const hector_math::Vector3d &origin, double resolution,
       std::string frame = Map::DEFAULT_FRAME, double gradient_x = 0, double gradient_y = 0 );

  Map( Map &&other ) = delete;
  Map( const Map &other ) = delete;

  Map &operator=( Map &&other ) = delete;
  Map &operator=( const Map &other ) = delete;

  map_id_t id() const { return id_; }

  bool getIndexAt( const hector_math::Vector2<double> &location, MapIndex &index ) const;

  bool getIndexAt( const hector_math::Vector2<double> &location, MapRealIndex &index ) const;

  hector_math::Vector2d get2DLocationForIndex( const MapIndex &index ) const;

  float getElevationAt( const hector_math::Vector2<double> &location ) const;

  float getElevationAt( const MapIndex &index ) const;

  float interpolateElevationAt( const hector_math::Vector2<double> &location,
                                InterpolationMethod method = InterpolationMethod::Bilinear ) const;

  float interpolateElevationAt( const MapRealIndex &index,
                                InterpolationMethod method = InterpolationMethod::Bilinear ) const;

  //! Get the bounding box of the map. This includes all unknown values in x and y.
  //! The z-values are taken from the elevation layer.
  //! The assumption is made that the map origin is not above or below all values in the map.
  Eigen::AlignedBox3d boundingBox() const;

  Eigen::Ref<const hector_math::GridMap<float>> elevation() const { return elevation_->data(); }

  MapLayer::SharedPtr elevationLayer() { return elevation_; }

  MapLayer::ConstSharedPtr elevationLayer() const { return elevation_; }

  SubMap::ConstSharedPtr getSubMap( const hector_math::Vector2d &location, Eigen::Index rows,
                                    Eigen::Index cols, const std::string &layer = "elevation" ) const;

  /// @brief The origin of the elevation specifies the center point of the elevation plane.
  const hector_math::Vector3d &origin() const { return info_.origin; }

  /// @brief The origin of the elevation in 2D (without the z value of the virtual plane).
  hector_math::Vector2d origin2D() const { return info_.origin.topRows<2>(); }

  /// @brief The frame specifies the coordinate system in which the elevation is defined.
  std::string frame() const { return frame_; }

  /// @brief The resolution of the map.
  double resolution() const { return resolution_; }

  /// @brief The z derivative in the x direction. Only relevant for integrators.
  ///   The orientation of a map is always identity and values relative to the elevation frame's x-y-plane.
  double gradientX() const { return info_.gradient_x; }

  /// @brief The z derivative in the y direction. See gradientX().
  double gradientY() const { return info_.gradient_y; }

  /// @brief Get the z value of the map plane at the given location (x, y).
  /// The map plane is defined by the origin and the gradients in x and y direction.
  double getPlaneZAt( const hector_math::Vector2<double> &location ) const
  {
    const double dx = location.x() - info_.origin.x();
    const double dy = location.y() - info_.origin.y();
    return info_.origin.z() + dx * info_.gradient_x + dy * info_.gradient_y;
  }

  Eigen::Index rows() const { return elevation_->rows(); }

  Eigen::Index cols() const { return elevation_->cols(); }

  Eigen::Vector2d size() const
  {
    return { static_cast<double>( rows() ) * resolution_,
             static_cast<double>( cols() ) * resolution_ };
  }

  /// @brief The timestamp of the latest update of the map.
  map_bag::clock::time_point timestamp() const { return timestamp_; }

  void setTimestamp( map_bag::clock::time_point timestamp ) { timestamp_ = timestamp; }

  const LayerMap &layers() const { return layers_; }

  //! Check if a layer with the given name exists
  bool hasLayer( const std::string &name ) const;

  /*!
   * @brief Get a layer by name as a LayerBase.
   * @return The layer with the given name or nullptr if no such layer exists.
   */
  LayerBase::SharedPtr getLayerBase( const std::string &name ) const;

  /*!
   * @brief Get a float layer by name.
   * @return The MapLayer with the given name or nullptr if no such layer exists or is not a
   *   MapLayer.
   */
  MapLayer::SharedPtr getLayer( const std::string &name ) const
  {
    return getLayerAs<MapLayer>( name );
  }

  /*!
   * @brief Get a data layer by name and type.
   * @tparam T The data type of the data layer.
   * @return The DataLayer<T> with the given name or nullptr if no such layer exists or is not a
   *   DataLayer<T>.
   */
  template<typename T>
  typename DataLayer<T>::SharedPtr getDataLayer( const std::string &name ) const
  {
    return getLayerAs<DataLayer<T>>( name );
  }

  /*!
   * @brief Get a layer by name and type.
   * @tparam T The data type of the layer.
   * @example getLayerAs<WritableMapLayer>( "elevation" ) returns a shared pointer to the elevatio
   *   layer if it is a WritableMapLayer or nullptr otherwise.
   * @return The layer with the given name or nullptr if no such layer exists or is not of type T.
   */
  template<typename T>
  typename T::SharedPtr getLayerAs( const std::string &name ) const
  {
    return std::dynamic_pointer_cast<T>( getLayerBase( name ) );
  }

  //! Set the id of the map. Do NOT use this method after a map has been added to a MapBag.
  void _setId( map_id_t value );

  //! For internal use only!
  void _setFrame( std::string frame ) { frame_ = std::move( frame ); }

  //! Internal function to add a layer to a map.
  void _addLayer( const LayerBase::SharedPtr &layer );

  //! Returns the maximum resolution factor across all layers in the map.
  int maxResolutionFactor() const;

  //! Returns the approximate memory usage of the Map in bytes.
  //! Note that this is only an approximation and may not include all overhead.
  size_t getMemoryUsage() const;

  //! Returns all transitions from this map.
  const std::vector<MapTransition> &transitions() const { return transitions_; }

  //! Returns all transitions from this map that lead to the given target map.
  std::vector<MapTransition> transitionsTo( const map_id_t &target_map_id ) const
  {
    std::vector<MapTransition> result;
    for ( const auto &t : transitions_ ) {
      if ( t.target_map_id == target_map_id )
        result.push_back( t );
    }
    return result;
  }

  //! Returns true if this map has any transitions.
  bool hasTransitions() const { return !transitions_.empty(); }

  //! Returns true if this map has at least one transition to the given target map.
  bool hasTransitionTo( const map_id_t &target_map_id ) const
  {
    return std::any_of( transitions_.begin(), transitions_.end(),
                        [&]( const auto &t ) { return t.target_map_id == target_map_id; } );
  }

private:
  void resizeMap( Eigen::Index new_rows, Eigen::Index new_cols, Eigen::Index x_offset,
                  Eigen::Index y_offset );

  void _finishUpdate( UpdateInformation &update_information );

  //! Fires the per-layer update listeners recorded in @p update_information. Must be called after
  //! the data mutex is released so subscriber callbacks may re-lock the map (deferred-notify
  //! design, mirroring the map-level notification).
  void _notifyLayerUpdateListeners( const UpdateInformation &update_information );

  mutable std::mutex bounding_box_mutex_;
  mutable Eigen::AlignedBox3d bounding_box_;

  struct MapInformation {
    hector_math::Vector3d origin; // The origin of the elevation.
    double gradient_x;            // The z derivative in the x direction.
    double gradient_y;            // The z derivative in the y direction.
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

  MapInformation info_;
  //! Resizing may change the origin location. This backbuffer allows use of the map while editing.
  MapInformation info_backbuffer_;
  double resolution_; // The resolution of the elevation.
  int max_resolution_factor_ = 1;
  LayerMap layers_{};
  WritableMapLayer::SharedPtr elevation_;
  map_id_t id_;
  std::string frame_;                    // The frame of the map.
  map_bag::clock::time_point timestamp_; // The timestamp of the last update to the map.
  std::vector<MapTransition> transitions_;
  //! Backbuffer for transitions, used by MapWriter during editing.
  std::vector<MapTransition> transitions_backbuffer_;
  friend class MapWriter;
  friend class MapBag;

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace map_bag

#endif // MAP_BAG_MAP_HPP
