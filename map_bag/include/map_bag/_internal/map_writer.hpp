//
// Created by stefan on 07.08.24.
//

#ifndef MAP_BAG_MAP_WRITER_HPP
#define MAP_BAG_MAP_WRITER_HPP

#include "map_bag/_internal/data_layer_writer.hpp"
#include "map_bag/_internal/map_layer_writer.hpp"
#include "map_bag/map.hpp"

namespace map_bag
{
struct DerivedLayerParameters;

class MapWriter
{
  explicit MapWriter( Map::SharedPtr map );

public:
  using UniquePtr = std::unique_ptr<MapWriter>;

  MapWriter( const MapWriter & ) = delete;
  MapWriter( MapWriter && ) = delete;

  ~MapWriter();

  /*!
   * @brief Returns true if the map has a layer with the given name that is writable.
   */
  bool hasWritableLayer( const std::string &name ) const;

  //! @brief Returns the names of all writable layers in the map.
  [[nodiscard]] std::vector<std::string> getWritableLayerNames() const;

  /*!
   * @param name The name of the layer.
   * @return A writer for the layer with the given name or nullptr if the layer does not exist or is not writable.
   */
  MapLayerWriter &getLayer( const std::string &name );

  const MapLayerWriter &getLayer( const std::string &name ) const;

  /*!
   * @brief Get a writer for a data layer.
   * @tparam T The data type of the layer.
   * @param name The name of the data layer.
   * @return A writer for the data layer.
   * @throws std::invalid_argument if the layer does not exist or is not a WritableDataLayer<T>.
   */
  template<typename T>
  DataLayerWriter<T> &getDataLayer( const std::string &name )
  {
    for ( const auto &writer : data_layer_writers_ ) {
      if ( writer->layerName() == name ) {
        auto *typed = dynamic_cast<DataLayerWriter<T> *>( writer.get() );
        if ( typed == nullptr )
          throw std::invalid_argument( "Layer " + name +
                                       " exists but was requested with a different type." );
        return *typed;
      }
    }
    const auto &layer = map_->getLayerAs<WritableDataLayer<T>>( name );
    if ( layer == nullptr )
      throw std::invalid_argument( "Layer " + name +
                                   " does not exist or is not a writable data layer." );
    // new, not make_unique: the constructor is private and only MapWriter is its friend.
    auto writer = std::unique_ptr<DataLayerWriter<T>>( new DataLayerWriter<T>( layer ) );
    auto *writer_ptr = writer.get();
    writer->setReadOnly( read_only_ );
    data_layer_writers_.push_back( std::move( writer ) );
    return *writer_ptr;
  }

  //! @copydoc getDataLayer<T>(const std::string &name)
  template<typename T>
  const DataLayerWriter<T> &getDataLayer( const std::string &name ) const
  {
    return const_cast<MapWriter *>( this )->getDataLayer<T>( name );
  }

  bool getIndexAt( const hector_math::Vector2<double> &location, MapIndex &index ) const;

  bool getIndexAt( const hector_math::Vector2<double> &location, MapRealIndex &index ) const;

  hector_math::Vector2d get2DLocationForIndex( const MapIndex &index ) const;
  hector_math::Vector2d origin2D() const;
  hector_math::Vector3d origin() const;

  //! Updates the origin of the map. X- and Y- will be snapped to the cell grid.
  //! Note that the cell data is not moved, only the origin is updated.
  void setOrigin( const hector_math::Vector3d &origin );

  //! @brief Returns the size of the map in meters.
  Eigen::Vector2d size() const;

  //! @brief Returns the number of rows in the elevation during editing.
  //! This returns the size of the back backbuffer which may differ from the maps current size.
  Eigen::Index rows() const;
  //! @brief Returns the number of cols in the elevation during editing. See rows() for details.
  Eigen::Index cols() const;

  /**
   * @brief Resizes the map to fit the given indexed block and updates the first_row and first_col
   *   to reflect the changes due to the resize.
   *   The updated values can be used to insert the block into the resized elevation.
   *
   * @param first_row The first row of the block in the elevation's coordinates that has to fit.
   * @param first_col The first column of the block.
   * @param rows The number of rows of the block that should fit into the resized elevation.
   * @param cols The number of columns of the block that should fit into the resized elevation.
   * @param exact If true, will resize to fit exactly, otherwise, the elevation may grow larger than necessary
   *   to avoid repeated reallocations. Even if false it may still grow one row and/or column more than necessary.
   */
  void resizeToFit( Eigen::Index &first_row, Eigen::Index &first_col, Eigen::Index rows,
                    Eigen::Index cols );

  /**
   * @brief Resizes the elevation to contain the specified location.
   *
   * @param location The location that the elevation should contain.
   */
  void resizeToContain( const hector_math::Vector2d &location );

  /**
   * @brief Resizes the elevation to contain the specified locations.
   *
   * @param a The first location.
   * @param b The second location.
   */
  void resizeToContain( const hector_math::Vector2d &a, const hector_math::Vector2d &b );

  double gradientX() const;

  void setGradientX( double value );

  double gradientY() const;

  void setGradientY( double value );

  //! Set the timestamp for the map. If none is set, the current time at the end of writing is used.
  void setTimestamp( map_bag::clock::time_point timestamp );

  //! Add a transition from this map to another map.
  void addTransition( const MapTransition &transition );

  //! Add a transition from this map to another map (move overload).
  void addTransition( MapTransition &&transition );

  //! Remove all transitions that match the given transition (by equality).
  //! @return The number of transitions removed.
  size_t removeTransition( const MapTransition &transition );

  //! Remove all transitions to the given target map.
  //! @return The number of transitions removed.
  size_t removeTransitionsTo( const map_id_t &target_map_id );

  //! Remove all transitions from this map.
  void clearTransitions();

  //! Returns the current transitions.
  const std::vector<MapTransition> &transitions() const;

  //! True if a merge froze this map's layer data, so layer-data writes and resizes throw. Map
  //! metadata (origin, gradient, timestamp, transitions) stays editable regardless.
  [[nodiscard]] bool isReadOnly() const { return read_only_; }

private:
  void updateDerivedLayerParameters( const std::string &name,
                                     const DerivedLayerParameters &parameters );

  void applyChanges();

  //! Freeze/unfreeze this map's layer data, propagating to every layer writer already handed out (so a
  //! reference obtained before the merge is frozen too). Called by MapBagWriter around a merge.
  void setReadOnly( bool value );

  //! @throws std::logic_error if a merge froze this map's layer data. Guards resize.
  void ensureWritable() const;

  Map::SharedPtr map_;
  bool read_only_ = false;
  std::vector<MapLayerWriter::UniquePtr> layer_writers_;
  std::vector<DataLayerWriterBase::UniquePtr> data_layer_writers_;
  Map::UpdateInformation update_information_;
  map_bag::clock::time_point timestamp_;
  bool changes_applied_ = false;

  friend class MapBagWriter;
};
} // namespace map_bag

#endif // MAP_BAG_MAP_WRITER_HPP
