//
// Created by stefan.
//

#ifndef MAP_BAG_ROS_INTEGRATORS_WAVEFRONT_DEBUG_LOGGER_HPP
#define MAP_BAG_ROS_INTEGRATORS_WAVEFRONT_DEBUG_LOGGER_HPP

#include "map_bag_ros/map_bag_publisher.hpp"
#include "map_bag_ros/message_conversions/point_cloud.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <geometry_msgs/msg/point.hpp>
#include <hector_math/containers/ring_buffer.h>
#include <hector_math/iterators/eigen_iterator.h>
#include <limits>
#include <map_bag/edit/map_bag_writer.hpp>
#include <map_bag/integrators/wavefront/candidate_manager.hpp>
#include <map_bag/integrators/wavefront/debug_logger.hpp>
#include <map_bag/integrators/wavefront/patch_operations.hpp>
#include <map_bag/layers/writable_layer.hpp>
#include <map_bag/math/index.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <unordered_map>
#include <unordered_set>
#include <visualization_msgs/msg/marker_array.hpp>

namespace map_bag_ros::integrators
{

//! Publishes wavefront integrator debug data via ROS topics. All publishers are lazily created on
//! the first call to keep startup cheap when only a subset of hooks is exercised. The candidate
//! state is rebuilt into a `MapBag` per call and re-published; consumers should subscribe with
//! transient_local QoS to receive the latest snapshot.
class WavefrontRosDebugLogger : public map_bag::integrators::wavefront::WavefrontDebugLogger
{
public:
  using SharedPtr = std::shared_ptr<WavefrontRosDebugLogger>;

  static constexpr std::chrono::seconds kEvictedRetention{ 1 };
  static constexpr std::chrono::seconds kCreatedRetention{ 3 };
  //! Upper bound on the map creations kept in the created-map bag and markers. They usually expire
  //! by kCreatedRetention first; this only caps a burst of creations within the retention window.
  static constexpr size_t kCreatedMapHistory = 5;
  static constexpr float kTextMarkerZOffset = 0.3;
  static constexpr float kTraversabilityZOffset = 0.02;

  WavefrontRosDebugLogger( rclcpp::Node::SharedPtr node, double resolution, std::string frame )
      : node_( std::move( node ) ), frame_( std::move( frame ) )
  {
    candidates_bag_ = std::make_shared<map_bag::MapBag>( resolution, frame_ );
    ceiling_bag_ = std::make_shared<map_bag::MapBag>( resolution, frame_ );
    evicted_bag_ = std::make_shared<map_bag::MapBag>( resolution, frame_ );
    created_bag_ = std::make_shared<map_bag::MapBag>( resolution, frame_ );
    for ( auto &bag : { candidates_bag_, ceiling_bag_, evicted_bag_, created_bag_ } )
      bag->addLayer( std::make_shared<map_bag::WritableMapBagLayer>( "variance" ) );
    // Only candidates carry a min_data grid, map patches collapse to a single resolved surface.
    for ( auto &bag : { candidates_bag_, ceiling_bag_, evicted_bag_ } )
      bag->addLayer( std::make_shared<map_bag::WritableMapBagLayer>( "min_data" ) );
    // The coarse layers mirror the patches' coarse grid, whose cell size is only known once the
    // integrator settings arrive, so they are added in configure().
    const std::set<std::string> patch_layers{ "elevation", "variance", "data_coarse",
                                              "data_min_coarse", "traversable_coarse" };
    std::set<std::string> candidate_layers = patch_layers;
    candidate_layers.insert( "min_data" );
    candidate_publisher_ = std::make_shared<map_bag_ros::MapBagPublisher>(
        *node_, "~/candidates", candidates_bag_, candidate_layers );
    ceiling_publisher_ = std::make_shared<map_bag_ros::MapBagPublisher>(
        *node_, "~/ceiling_patches", ceiling_bag_, candidate_layers );
    evicted_publisher_ = std::make_shared<map_bag_ros::MapBagPublisher>(
        *node_, "~/evicted_candidates", evicted_bag_, candidate_layers );
    created_publisher_ = std::make_shared<map_bag_ros::MapBagPublisher>(
        *node_, "~/created_map_patches", created_bag_, patch_layers );
  }

  void beginIntegration( const map_bag::integrators::Sensor &sensor,
                         const map_bag::clock::time_point &stamp ) override
  {
    // Timing is bucketed per sensor (different sensors have different point densities, so their
    // section costs are not comparable). Remember which sensor the following sections belong to.
    current_sensor_ = sensor.name.empty() ? "sensor" : sensor.name;
    if ( sensor_section_stats_.try_emplace( current_sensor_ ).second )
      sensor_order_.push_back( current_sensor_ );
    last_sensor_pos_ = sensor.pose.translation();
    last_stamp_ = stamp;
    publishSensorMarker();
    publishSensorFovMarker( sensor );
  }

  void logInputCloud( const map_bag::PointCloud &cloud ) override
  {
    ScopedPause pause( *this );
    auto &pub = getOrCreate<sensor_msgs::msg::PointCloud2>( "~/input_cloud" );
    auto msg = map_bag_ros::message_conversions::pointCloudToMsg( cloud, true );
    msg.header.frame_id = cloud.header.frame.empty() ? frame_ : cloud.header.frame;
    pub.publish( msg );
  }

  void logFilteredSurfacePoints( const std::vector<Eigen::Vector3f> &points,
                                 const std::string &frame ) override
  {
    ScopedPause pause( *this );
    auto &pub = getOrCreate<sensor_msgs::msg::PointCloud2>( "~/filtered_cloud" );
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = frame.empty() ? frame_ : frame;
    msg.header.stamp = node_->now();
    addXyzFields( msg );
    msg.point_step = 12;
    msg.height = 1;
    msg.data.resize( msg.point_step * points.size() );
    auto *data = reinterpret_cast<float *>( msg.data.data() );
    for ( const auto &p : points ) {
      *data++ = p.x();
      *data++ = p.y();
      *data++ = p.z();
    }
    msg.width = static_cast<uint32_t>( points.size() );
    msg.row_step = msg.point_step * msg.width;
    msg.is_dense = true;
    pub.publish( msg );
  }

  void logCandidates( const map_bag::integrators::wavefront::CandidateManager &candidates,
                      double resolution, const std::string &frame ) override
  {
    ScopedPause pause( *this );
    snapshotCandidates( candidates );
    pruneEvictedHistory( last_stamp_ );
    pruneCreatedHistory( last_stamp_ );
    publishCandidatesAsBag( candidates );
    publishEvictedBag();
    publishCandidateMarkers( candidates, resolution, frame );
  }

  void logEvictedCandidate( const map_bag::integrators::wavefront::CandidatePatch &patch ) override
  {
    if ( patch.percentage_known < 0.1f || !evictedHistoryNeeded() )
      return;
    // The manager owns its candidates by value and reuses the slot right after this call, so the
    // patch has to be copied to outlive the eviction.
    evicted_history_.push_back(
        EvictedEntry{ std::make_shared<map_bag::integrators::wavefront::CandidatePatch>( patch ),
                      last_stamp_, last_sensor_pos_ } );
  }

  void configure( const map_bag::integrators::wavefront::WavefrontIntegratorSettings &settings ) override
  {
    settings_ = settings;
    const int coarse_factor = settings.coarse_resolution_factor;
    for ( auto &bag : { candidates_bag_, ceiling_bag_, evicted_bag_, created_bag_ } ) {
      if ( bag->hasLayer( "data_coarse" ) )
        continue;
      bag->addLayer( std::make_shared<map_bag::WritableMapBagLayer>(
          "data_coarse", map_bag::UnknownValue, coarse_factor ) );
      bag->addLayer( std::make_shared<map_bag::WritableMapBagLayer>(
          "data_min_coarse", map_bag::UnknownValue, coarse_factor ) );
      bag->addLayer( std::make_shared<map_bag::WritableMapBagLayer>(
          "traversable_coarse", map_bag::UnknownValue, coarse_factor ) );
    }
  }

  void logMapData( const std::vector<map_bag::integrators::wavefront::WavefrontMapData> &map_data,
                   const std::string &frame ) override
  {
    ScopedPause pause( *this );
    auto &pub = getOrCreate<visualization_msgs::msg::MarkerArray>( "~/maps_info" );
    visualization_msgs::msg::MarkerArray msg;
    msg.markers.push_back( makeDeleteAllMarker( "patches" ) );
    const std::string &out_frame = frame.empty() ? frame_ : frame;
    auto traversability_marker = makeTraversabilityMarker( out_frame );
    const auto traversability_color = makeColor( 0.2f, 1.0f, 0.2f );
    int id = 0;
    for ( const auto &map : map_data ) {
      if ( !map.map )
        continue;
      const std::string ns = map.map->id();
      msg.markers.push_back( makeDeleteAllMarker( ns ) );
      for ( Eigen::Index row = 0; row < map.patches.rows(); ++row ) {
        for ( Eigen::Index col = 0; col < map.patches.cols(); ++col ) {
          const auto &patch = map.patches( row, col );
          if ( !patch )
            continue;
          visualization_msgs::msg::Marker marker;
          marker.ns = ns;
          marker.id = ++id;
          marker.header.frame_id = out_frame;
          marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
          marker.action = visualization_msgs::msg::Marker::ADD;
          marker.pose.position.x = patch->origin.x();
          marker.pose.position.y = patch->origin.y();
          marker.pose.position.z = patch->origin.z() + kTextMarkerZOffset;
          marker.scale.z = 0.05;
          marker.color.r = marker.color.b = marker.color.a = 1.0f;
          std::ostringstream text;
          text << "z:" << std::fixed << std::setprecision( 2 ) << patch->origin.z() << "\n";
          text << "known:" << static_cast<int>( patch->percentage_known * 100.0f ) << "%\n";
          const double map_z = map.map->getPlaneZAt( patch->origin.head<2>() );
          text << "strong:"
               << ( patch->isStronglyInMap( map_z, settings_.split_threshold ) ? "T" : "F" ) << "\n";
          text << traversabilityText( *patch ) << "\n";
          text << "last:"
               << std::chrono::duration_cast<std::chrono::milliseconds>( last_stamp_ -
                                                                         patch->last_update )
                      .count()
               << "ms";
          marker.text = text.str();
          msg.markers.push_back( marker );
          appendTraversabilityLines( *patch, map.map->resolution(), traversability_color,
                                     traversability_marker );
        }
      }
    }
    // RViz warns about a LINE_LIST without points; the DELETEALL above still clears the marker of
    // a previous cycle when no patch is traversable now.
    if ( !traversability_marker.points.empty() )
      msg.markers.push_back( std::move( traversability_marker ) );
    pub.publish( msg );
    publishConnectionGraph( map_data, frame );
  }

  //! Snapshots the new map's patches into the created-map bag and republishes the creation
  //! markers. The patches are copied because the candidates they came from are dropped right
  //! after the creation and the map patches keep being updated afterwards. Unlike the per-cycle
  //! hooks this runs regardless of subscribers: map creation is rare and the latched snapshot
  //! should still be there for a subscriber that connects within kCreatedRetention.
  void logMapCreated( const map_bag::integrators::wavefront::MapCreationInfo &info ) override
  {
    ScopedPause pause( *this );
    created_history_.push_back( makeCreatedMapEntry( info, settings_ ) );
    while ( created_history_.size() > kCreatedMapHistory ) created_history_.pop_front();
    const auto &entry = created_history_.back();
    RCLCPP_INFO( node_->get_logger(),
                 "Created map %s (%ldx%ld patches) from %zu candidate patches, %zu patches adopted "
                 "from neighbouring maps, %zu patch connections and %zu map transitions.",
                 entry.map_id.c_str(), info.map_data.patches.rows(), info.map_data.patches.cols(),
                 info.region.patches.size(), info.connected_map_patches.size(),
                 entry.connections.size(), entry.transitions.size() );
    publishCreatedBag();
    publishCreatedMapMarkers();
  }

  void logMapMerge( const map_bag::integrators::wavefront::WavefrontMapData &target,
                    const map_bag::integrators::wavefront::WavefrontMapData &merged,
                    const map_bag::clock::time_point & ) override
  {
    RCLCPP_INFO( node_->get_logger(),
                 "Merging map %s (%ldx%ld patches) into map %s (%ldx%ld patches).",
                 merged.map->id().c_str(), merged.patches.rows(), merged.patches.cols(),
                 target.map->id().c_str(), target.patches.rows(), target.patches.cols() );
  }

  void beginSection( const char *name ) override
  {
    const size_t depth = section_stack_.size();
    if ( section_depth_.find( name ) == section_depth_.end() ) {
      section_depth_[name] = depth;
      section_order_.push_back( name );
    }
    section_stack_.push_back( { name, std::chrono::high_resolution_clock::now() } );
  }

  void endSection( const char *name ) override
  {
    if ( section_stack_.empty() || section_stack_.back().name != name )
      return;
    const auto &entry = section_stack_.back();
    const auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::high_resolution_clock::now() - entry.start ) -
                          entry.paused;
    section_stack_.pop_back();
    sensor_section_stats_[current_sensor_][name].update( duration.count() );
    if ( section_stack_.empty() ) {
      const auto now = map_bag::clock::now();
      if ( now - last_stats_print_ >= std::chrono::seconds( 5 ) ) {
        last_stats_print_ = now;
        printStats();
      }
    }
  }

private:
  template<typename MsgT>
  rclcpp::Publisher<MsgT> &getOrCreate( const std::string &topic )
  {
    auto it = publishers_.find( topic );
    if ( it == publishers_.end() ) {
      auto publisher = node_->create_publisher<MsgT>( topic, rclcpp::QoS( 1 ).transient_local() );
      it = publishers_.try_emplace( topic, publisher ).first;
    }
    return *std::dynamic_pointer_cast<rclcpp::Publisher<MsgT>>( it->second );
  }

  //! Prints one row per section (tree-indented) and one column group per sensor, each showing
  //! mean/std/max/N in microseconds. Sections that no sensor exercised are omitted; cells for a
  //! sensor that did not run a given section are shown as dashes. Columns are padded by display
  //! width (the tree prefix uses multi-byte middle dots, so byte length != column width).
  void printStats()
  {
    if ( sensor_order_.empty() )
      return;

    // Per-sensor field widths; the header sub-row and every cell share them so columns line up.
    constexpr int kMeanW = 6, kStdW = 5, kMaxW = 6, kNW = 5;
    constexpr int kGroupW = kMeanW + 1 + kStdW + 1 + kMaxW + 1 + kNW;

    auto labelOf = [this]( const std::string &sname ) {
      return makePrefix( section_depth_.at( sname ) ) + " " + sname;
    };
    auto labelWidth = [this]( const std::string &sname ) {
      return prefixWidth( section_depth_.at( sname ) ) + 1 + sname.size();
    };

    // Left column wide enough for the widest label and the "section" header.
    size_t label_w = std::string( "section" ).size();
    for ( const auto &sname : section_order_ ) label_w = std::max( label_w, labelWidth( sname ) );

    auto padLeft = [&]( std::string &line, const std::string &label, size_t display_width ) {
      line += label;
      for ( size_t i = display_width; i < label_w; ++i ) line += ' ';
    };

    char buf[96];
    // Header row 1: sensor names over their column groups.
    std::string header1;
    padLeft( header1, "", 0 );
    for ( const auto &sensor : sensor_order_ ) {
      std::snprintf( buf, sizeof( buf ), " | %-*s", kGroupW, sensor.c_str() );
      header1 += buf;
    }
    // Header row 2: field labels, aligned to the cell field widths.
    std::string header2;
    padLeft( header2, "section", 7 );
    for ( size_t i = 0; i < sensor_order_.size(); ++i ) {
      std::snprintf( buf, sizeof( buf ), " | %*s %*s %*s %*s", kMeanW, "mean", kStdW, "std", kMaxW,
                     "max", kNW, "N" );
      header2 += buf;
    }

    std::printf( "wavefront timing per sensor (us):\n%s\n%s\n", header1.c_str(), header2.c_str() );

    for ( const auto &sname : section_order_ ) {
      // Skip sections no sensor exercised this window.
      bool any = false;
      for ( const auto &sensor : sensor_order_ ) {
        const auto &sections = sensor_section_stats_.at( sensor );
        auto it = sections.find( sname );
        if ( it != sections.end() && it->second.count ) {
          any = true;
          break;
        }
      }
      if ( !any )
        continue;

      std::string line;
      padLeft( line, labelOf( sname ), labelWidth( sname ) );
      for ( const auto &sensor : sensor_order_ ) {
        const auto &sections = sensor_section_stats_.at( sensor );
        auto it = sections.find( sname );
        if ( it != sections.end() && it->second.count ) {
          const auto &s = it->second;
          std::snprintf( buf, sizeof( buf ), " | %*.0f %*.0f %*ld %*zu", kMeanW, s.mean(), kStdW,
                         s.stddev(), kMaxW, s.max_us, kNW, s.count );
        } else {
          std::snprintf( buf, sizeof( buf ), " | %*s %*s %*s %*s", kMeanW, "-", kStdW, "-", kMaxW,
                         "-", kNW, "-" );
        }
        line += buf;
      }
      std::printf( "%s\n", line.c_str() );
    }
    std::fflush( stdout );
  }

  static std::string makePrefix( size_t depth )
  {
    std::string prefix;
    for ( size_t i = 0; i <= depth; ++i ) {
      if ( i > 0 )
        prefix += ' ';
      prefix += "\xc2\xb7"; // UTF-8 middle dot ·
    }
    return prefix;
  }

  //! Display width (terminal columns) of makePrefix( depth ): depth+1 dots plus depth separators.
  static size_t prefixWidth( size_t depth ) { return 2 * depth + 1; }

  static visualization_msgs::msg::Marker makeDeleteAllMarker( const std::string &ns )
  {
    visualization_msgs::msg::Marker marker;
    marker.ns = ns;
    marker.action = visualization_msgs::msg::Marker::DELETEALL;
    return marker;
  }

  static void addXyzFields( sensor_msgs::msg::PointCloud2 &msg )
  {
    sensor_msgs::msg::PointField field;
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    for ( const auto &[name, offset] : std::initializer_list<std::pair<const char *, uint32_t>>{
              { "x", 0 }, { "y", 4 }, { "z", 8 } } ) {
      field.name = name;
      field.offset = offset;
      msg.fields.push_back( field );
    }
  }

  //! Copies the candidates so publishConnectionGraph (called from logMapData, after the manager
  //! reference has gone out of scope) can still see them. The manager owns its candidates by value,
  //! so nothing can be borrowed across calls. Skipped while nobody listens to the graph.
  void snapshotCandidates( const map_bag::integrators::wavefront::CandidateManager &candidates )
  {
    last_candidates_.clear();
    auto &pub = getOrCreate<visualization_msgs::msg::MarkerArray>( "~/connection_graph" );
    if ( pub.get_subscription_count() == 0 )
      return;
    last_candidates_.assign( candidates.begin(), candidates.end() );
  }

  void publishCandidatesAsBag( const map_bag::integrators::wavefront::CandidateManager &candidates )
  {
    if ( candidate_publisher_->get_subscription_count() == 0 &&
         ceiling_publisher_->get_subscription_count() == 0 )
      return;
    auto writer = candidates_bag_->lockForWrite();
    auto ceiling_writer = ceiling_bag_->lockForWrite();
    writer->clear();
    ceiling_writer->clear();
    for ( const auto &patch : candidates ) {
      auto &target = patch.ceilingProbability() > 0.5f ? *ceiling_writer : *writer;
      addPatchAsMap( target, patch, candidates_bag_->resolution(), frame_ );
    }
  }

  //! Adds the patch to the bag as a standalone map holding its elevation and debug layers.
  //! Templated on the patch type so candidates also get their candidate-only layers written.
  template<typename PatchT>
  static map_bag::MapWriter &addPatchAsMap( map_bag::MapBagWriter &writer, const PatchT &patch,
                                            double resolution, const std::string &frame )
  {
    auto map = std::make_shared<map_bag::Map>( map_bag::integrators::extractElevation( patch.cells ),
                                               patch.origin, resolution, frame, patch.gradient_x,
                                               patch.gradient_y );
    auto &map_writer = writer.addMap( map );
    writePatchLayers( map_writer, patch );
    return map_writer;
  }

  //! Fills the debug layers shared by all patch bags from the patch grids.
  static void writePatchLayers( map_bag::MapWriter &map_writer,
                                const map_bag::integrators::wavefront::WavefrontPatch &patch )
  {
    namespace wavefront = map_bag::integrators::wavefront;
    map_writer.getLayer( "variance" ).map() = map_bag::integrators::extractVariance( patch.cells );
    map_writer.getLayer( "data_coarse" ).map() = wavefront::extractCoarseMax( patch.coarse_cells );
    map_writer.getLayer( "data_min_coarse" ).map() =
        wavefront::extractCoarseMin( patch.coarse_cells );
    map_writer.getLayer( "traversable_coarse" ).map() =
        wavefront::extractCoarseTraversable( patch.coarse_cells );
  }

  //! Candidates additionally carry the per-cell elevation lower bound used for connectivity.
  static void writePatchLayers( map_bag::MapWriter &map_writer,
                                const map_bag::integrators::wavefront::CandidatePatch &patch )
  {
    writePatchLayers(
        map_writer, static_cast<const map_bag::integrators::wavefront::WavefrontPatch &>( patch ) );
    map_writer.getLayer( "min_data" ).map() = patch.min_data;
  }

  //! "trav:<traversable coarse cells>/<known coarse cells>". The edge traversability matrix is
  //! shown as lines instead, see appendTraversabilityLines.
  static std::string traversabilityText( const map_bag::integrators::wavefront::WavefrontPatch &patch )
  {
    int known = 0;
    int traversable = 0;
    for ( Eigen::Index col = 0; col < patch.coarse_cells.cols(); ++col ) {
      for ( Eigen::Index row = 0; row < patch.coarse_cells.rows(); ++row ) {
        const auto &cell = patch.coarse_cells( row, col );
        if ( !map_bag::IsKnownValue( cell.max ) )
          continue;
        ++known;
        traversable += cell.traversable ? 1 : 0;
      }
    }
    return "trav:" + std::to_string( traversable ) + "/" + std::to_string( known );
  }

  static std_msgs::msg::ColorRGBA makeColor( float r, float g, float b )
  {
    std_msgs::msg::ColorRGBA color;
    color.r = r;
    color.g = g;
    color.b = b;
    color.a = 1.0f;
    return color;
  }

  static void addPoint( visualization_msgs::msg::Marker &marker, const Eigen::Vector3d &position )
  {
    geometry_msgs::msg::Point point;
    point.x = position.x();
    point.y = position.y();
    point.z = position.z();
    marker.points.push_back( point );
  }

  static visualization_msgs::msg::Marker makeTraversabilityMarker( const std::string &frame )
  {
    visualization_msgs::msg::Marker marker;
    marker.ns = "traversability";
    marker.id = 0;
    marker.header.frame_id = frame;
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.015;
    return marker;
  }

  //! Appends the patch's edge traversability matrix to a LINE_LIST marker: one line per traversable
  //! pair of patch edges, drawn between the two edge midpoints slightly above the patch plane. The
  //! two opposite pairs form a cross through the patch centre, the four adjacent pairs its
  //! diagonals. Matrix indices are the sides used in updatePatchStatistics: 0 left (-y), 1 right
  //! (+y), 2 top (-x), 3 bottom (+x).
  static void appendTraversabilityLines( const map_bag::integrators::wavefront::WavefrontPatch &patch,
                                         double resolution, const std_msgs::msg::ColorRGBA &color,
                                         visualization_msgs::msg::Marker &marker )
  {
    if ( patch.ceiling_log_odds >
         map_bag::integrators::wavefront::WavefrontPatch::INITIAL_CEILING_LOG_ODDS )
      return;
    const double half_extent = patch.cells.rows() * resolution / 2.0;
    const Eigen::Vector2d edge_offsets[4] = {
        { 0.0, -half_extent }, { 0.0, half_extent }, { -half_extent, 0.0 }, { half_extent, 0.0 } };
    auto edgePoint = [&]( int side ) {
      const Eigen::Vector2d &offset = edge_offsets[side];
      geometry_msgs::msg::Point point;
      point.x = patch.origin.x() + offset.x();
      point.y = patch.origin.y() + offset.y();
      point.z = patch.origin.z() + patch.gradient_x * offset.x() + patch.gradient_y * offset.y() +
                kTraversabilityZOffset;
      return point;
    };
    for ( int from = 0; from < 4; ++from ) {
      for ( int to = from + 1; to < 4; ++to ) {
        if ( !patch.traversability.isTraversable( from, to ) )
          continue;
        marker.points.push_back( edgePoint( from ) );
        marker.points.push_back( edgePoint( to ) );
        marker.colors.push_back( color );
        marker.colors.push_back( color );
      }
    }
  }

  void publishCandidateMarkers( const map_bag::integrators::wavefront::CandidateManager &candidates,
                                double resolution, const std::string &frame )
  {
    if ( candidateMarkerSubscriberCount() == 0 )
      return;
    auto &text_pub = getOrCreate<visualization_msgs::msg::MarkerArray>( "~/candidates_info" );

    visualization_msgs::msg::MarkerArray text_msg;
    // A single DELETEALL clears every namespace on the topic (floor, ceiling and evicted). Floor,
    // ceiling and evicted markers are all re-added to this one message so a second message's
    // DELETEALL can never wipe them.
    text_msg.markers.push_back( makeDeleteAllMarker( "" ) );

    const auto &now = last_stamp_;
    const std::string &out_frame = frame.empty() ? frame_ : frame;
    auto traversability_marker = makeTraversabilityMarker( out_frame );
    const auto traversability_color = makeColor( 0.0f, 1.0f, 0.0f );
    int floor_text_id = 0;
    int ceiling_text_id = 0;
    for ( const auto &patch : candidates ) {
      const bool is_ceiling = patch.ceilingProbability() > 0.5f;
      visualization_msgs::msg::Marker marker;
      marker.ns = is_ceiling ? "ceiling_patches" : "floor_patches";
      marker.id = is_ceiling ? ++ceiling_text_id : ++floor_text_id;
      marker.header.frame_id = out_frame;
      marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.position.x = patch.origin.x();
      marker.pose.position.y = patch.origin.y();
      marker.pose.position.z = patch.origin.z() + kTextMarkerZOffset;
      marker.scale.z = 0.05;
      marker.color.a = 1.0f;
      if ( is_ceiling ) {
        marker.color.r = 1.0f; // dark orange
        marker.color.g = 0.55f;
      } else if ( patch.percentage_known > 0.6f )
        marker.color.g = 1.0f;
      else if ( !patch.traversability.valid() )
        marker.color.r = marker.color.b = 0.5f;
      else
        marker.color.b = 1.0f;
      std::ostringstream text;
      text << "idx:" << patch.index.row << "/" << patch.index.col << "-";
      text << "z:" << std::fixed << std::setprecision( 2 ) << patch.origin.z()
           << "(seed:" << patch.seed_z << ")\n";
      text << "known:" << static_cast<int>( patch.percentage_known * 100.0f ) << "%|";
      text << "ceil:" << patch.ceiling_log_odds << "("
           << static_cast<int>( patch.ceilingProbability() * 100.0f )
           << "%)\npv:" << ( patch.plane_valid ? "T" : "F" ) << "-";
      text << "ell:" << std::setprecision( 4 ) << patch.last_ell << std::setprecision( 2 ) << "\n";
      text << "min:" << patch.min << "/max:" << patch.max << "\n";
      text << traversabilityText( patch ) << "\n";
      const double gamma =
          std::atan2( patch.origin.z() - last_sensor_pos_.z(),
                      ( patch.origin.head<2>() - last_sensor_pos_.head<2>() ).norm() );
      const double d_plane = patch.planeDistanceTo( last_sensor_pos_ );
      text << "gamma:" << static_cast<int>( gamma * 180.0 / M_PI ) << "deg" << "|d_pl:" << d_plane
           << "m\n";
      text << "age:"
           << std::chrono::duration_cast<std::chrono::milliseconds>( now - patch.creation_time ).count()
           << "ms|last:"
           << std::chrono::duration_cast<std::chrono::milliseconds>( now - patch.last_update ).count()
           << "ms|d:" << ( patch.origin - last_sensor_pos_ ).norm() << "m\n";
      text << "score:" << patch.score;
      marker.text = text.str();
      text_msg.markers.push_back( marker );
      appendTraversabilityLines( patch, resolution, traversability_color, traversability_marker );
    }
    // RViz warns about a LINE_LIST without points; the DELETEALL above still clears the marker of
    // a previous cycle when no candidate is traversable now.
    if ( !traversability_marker.points.empty() )
      text_msg.markers.push_back( std::move( traversability_marker ) );
    appendEvictedTextMarkers( text_msg, out_frame );
    text_pub.publish( text_msg );
  }

  void publishSensorMarker()
  {
    ScopedPause pause( *this );
    auto &pub = getOrCreate<visualization_msgs::msg::Marker>( "~/sensor_position" );
    visualization_msgs::msg::Marker marker;
    marker.ns = "sensor_position";
    marker.id = 0;
    marker.header.frame_id = frame_;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = last_sensor_pos_.x();
    marker.pose.position.y = last_sensor_pos_.y();
    marker.pose.position.z = last_sensor_pos_.z();
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker.scale.y = marker.scale.z = 0.15;
    marker.color.r = 1.0f;
    marker.color.g = 1.0f;
    marker.color.a = 1.0f;
    pub.publish( marker );
  }

  //! Publishes the sensor's angular field of view as a semi-transparent red volume (spherical
  //! frustum bounded by the min/max range, azimuth and elevation limits) into the "sensor_fovs"
  //! marker array. One marker is retained per sensor (namespaced by Sensor::name), so multiple
  //! sensors are shown simultaneously and each refreshes in place as it integrates. The sensor
  //! pose is in the map frame (frame_) by the time it reaches the logger.
  void publishSensorFovMarker( const map_bag::integrators::Sensor &sensor )
  {
    ScopedPause pause( *this );
    auto &pub = getOrCreate<visualization_msgs::msg::MarkerArray>( "~/sensor_fovs" );

    const std::string ns = sensor.name.empty() ? "sensor_fov" : sensor.name;
    visualization_msgs::msg::Marker marker;
    marker.ns = ns;
    marker.id = 0;
    marker.header.frame_id = frame_;
    marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker.scale.y = marker.scale.z = 1.0;
    marker.color.r = 1.0f;
    marker.color.a = 0.3f;
    appendFovTriangles( sensor, marker.points );
    sensor_fov_markers_[ns] = std::move( marker );

    // Republish all known sensor FOVs in one message so a single transient_local snapshot carries
    // every sensor; stamps are refreshed so the markers track the current TF.
    const auto stamp = node_->now();
    visualization_msgs::msg::MarkerArray msg;
    msg.markers.reserve( sensor_fov_markers_.size() );
    for ( const auto &[name, stored] : sensor_fov_markers_ ) {
      msg.markers.push_back( stored );
      msg.markers.back().header.stamp = stamp;
    }
    pub.publish( msg );
  }

  //! Tessellates the sensor FOV volume surface into a TRIANGLE_LIST (appended to `points`): outer
  //! and inner spherical caps plus the bounding elevation walls, and the azimuth walls for sensors
  //! that do not span the full circle. Vertices are emitted directly in the map frame via the pose.
  static void appendFovTriangles( const map_bag::integrators::Sensor &sensor,
                                  std::vector<geometry_msgs::msg::Point> &points )
  {
    const double h_min = sensor.horizontal_fov_min;
    const double h_max = sensor.horizontal_fov_max;
    const double v_min = sensor.vertical_fov_min;
    const double v_max = sensor.vertical_fov_max;
    const double r_min = sensor.min_distance_to_sensor;
    const double r_max = sensor.max_distance_to_sensor;
    constexpr double kSeg = 10.0 * M_PI / 180.0; // angular tessellation step
    const int na = std::max( 1, static_cast<int>( std::ceil( ( h_max - h_min ) / kSeg ) ) );
    const int ne = std::max( 1, static_cast<int>( std::ceil( ( v_max - v_min ) / kSeg ) ) );
    const double da = ( h_max - h_min ) / na;
    const double de = ( v_max - v_min ) / ne;
    // A half-width >= pi covers the whole circle (matches Sensor::isInFieldOfView), so the azimuth
    // walls would close on themselves and are skipped.
    const bool full_circle = 0.5 * ( h_max - h_min ) - 1e-6 >= M_PI;

    auto toPoint = []( const Eigen::Vector3d &p ) {
      geometry_msgs::msg::Point out;
      out.x = p.x();
      out.y = p.y();
      out.z = p.z();
      return out;
    };
    // FOV bounds are defined in the reference frame (x-forward, z-up); map back into the sensor's
    // native local frame (optical for depth/ToF cameras) before applying the pose.
    const Eigen::Matrix3d local_from_fov = sensor.fovFrameRotation().transpose();
    auto fovPoint = [&]( double az, double el, double r ) -> Eigen::Vector3d {
      const double ce = std::cos( el );
      const Eigen::Vector3d v( r * ce * std::cos( az ), r * ce * std::sin( az ), r * std::sin( el ) );
      return sensor.pose * ( local_from_fov * v );
    };
    auto addQuad = [&]( const Eigen::Vector3d &a, const Eigen::Vector3d &b,
                        const Eigen::Vector3d &c, const Eigen::Vector3d &d ) {
      for ( const auto &p : { a, b, c, a, c, d } ) points.push_back( toPoint( p ) );
    };

    // Outer (r_max) and inner (r_min) spherical surfaces.
    for ( int ia = 0; ia < na; ++ia ) {
      const double a0 = h_min + ia * da, a1 = a0 + da;
      for ( int ie = 0; ie < ne; ++ie ) {
        const double e0 = v_min + ie * de, e1 = e0 + de;
        addQuad( fovPoint( a0, e0, r_max ), fovPoint( a1, e0, r_max ), fovPoint( a1, e1, r_max ),
                 fovPoint( a0, e1, r_max ) );
        addQuad( fovPoint( a0, e0, r_min ), fovPoint( a0, e1, r_min ), fovPoint( a1, e1, r_min ),
                 fovPoint( a1, e0, r_min ) );
      }
    }
    // Elevation walls (bottom at v_min, top at v_max): vary azimuth and radius.
    for ( int ia = 0; ia < na; ++ia ) {
      const double a0 = h_min + ia * da, a1 = a0 + da;
      addQuad( fovPoint( a0, v_min, r_min ), fovPoint( a1, v_min, r_min ),
               fovPoint( a1, v_min, r_max ), fovPoint( a0, v_min, r_max ) );
      addQuad( fovPoint( a0, v_max, r_min ), fovPoint( a0, v_max, r_max ),
               fovPoint( a1, v_max, r_max ), fovPoint( a1, v_max, r_min ) );
    }
    // Azimuth walls (left at h_min, right at h_max): vary elevation and radius.
    if ( !full_circle ) {
      for ( int ie = 0; ie < ne; ++ie ) {
        const double e0 = v_min + ie * de, e1 = e0 + de;
        addQuad( fovPoint( h_min, e0, r_min ), fovPoint( h_min, e0, r_max ),
                 fovPoint( h_min, e1, r_max ), fovPoint( h_min, e1, r_min ) );
        addQuad( fovPoint( h_max, e0, r_min ), fovPoint( h_max, e1, r_min ),
                 fovPoint( h_max, e1, r_max ), fovPoint( h_max, e0, r_max ) );
      }
    }
  }

  //! Evicted candidates have to be copied out of the manager, which is only worth doing while their
  //! bag or their text markers (published together with the candidate markers) have a listener.
  bool evictedHistoryNeeded()
  {
    return evicted_publisher_->get_subscription_count() > 0 || candidateMarkerSubscriberCount() > 0;
  }

  size_t candidateMarkerSubscriberCount()
  {
    return getOrCreate<visualization_msgs::msg::MarkerArray>( "~/candidates_info" )
        .get_subscription_count();
  }

  void pruneEvictedHistory( const map_bag::clock::time_point &stamp )
  {
    while ( !evicted_history_.empty() &&
            stamp - evicted_history_.front().evicted_at > kEvictedRetention ) {
      evicted_history_.pop_front();
    }
  }

  //! Drops the map creations older than kCreatedRetention and republishes the bag and markers so
  //! the expired patches and their connections disappear.
  void pruneCreatedHistory( const map_bag::clock::time_point &stamp )
  {
    bool pruned = false;
    while ( !created_history_.empty() &&
            stamp - created_history_.front().created_at > kCreatedRetention ) {
      created_history_.pop_front();
      pruned = true;
    }
    if ( !pruned )
      return;
    publishCreatedBag();
    publishCreatedMapMarkers();
  }

  void publishEvictedBag()
  {
    if ( evicted_publisher_->get_subscription_count() == 0 )
      return;
    auto writer = evicted_bag_->lockForWrite();
    writer->clear();
    for ( const auto &entry : evicted_history_ ) {
      addPatchAsMap( *writer, *entry.patch, evicted_bag_->resolution(), frame_ );
    }
  }

  //! Rebuilds the created-map bag from the retained creations: every patch of every retained map
  //! becomes one small map, so the patch grids the maps were built from stay inspectable after the
  //! candidates they came from are gone.
  void publishCreatedBag()
  {
    auto writer = created_bag_->lockForWrite();
    writer->clear();
    for ( const auto &entry : created_history_ ) {
      for ( const auto &patch : entry.patches )
        addPatchAsMap( *writer, patch.patch, created_bag_->resolution(), frame_ );
    }
  }

  //! Appends the evicted-candidate text markers (ns "evicted_patches") to the candidate text
  //! message so they share its single DELETEALL on "~/candidates_info"; a separate message would
  //! race, its DELETEALL wiping the floor/ceiling markers (and vice versa).
  void appendEvictedTextMarkers( visualization_msgs::msg::MarkerArray &text_msg,
                                 const std::string &out_frame )
  {
    int text_id = 0;
    for ( const auto &entry : evicted_history_ ) {
      const auto &patch = entry.patch;
      visualization_msgs::msg::Marker marker;
      marker.ns = "evicted_patches";
      marker.id = ++text_id;
      marker.header.frame_id = out_frame;
      marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.position.x = patch->origin.x();
      marker.pose.position.y = patch->origin.y();
      marker.pose.position.z = patch->origin.z() + kTextMarkerZOffset;
      marker.scale.z = 0.05;
      marker.color.r = 0.55f; // dark red
      marker.color.a = 1.0f;
      std::ostringstream text;
      text << "evicted\n";
      text << "idx:" << patch->index.row << "/" << patch->index.col << "-";
      text << "z:" << std::fixed << std::setprecision( 2 ) << patch->origin.z() << "\n";
      text << "known:" << static_cast<int>( patch->percentage_known * 100.0f ) << "%\n";
      text << "ceil:" << static_cast<int>( patch->ceilingProbability() * 100.0f )
           << "%|pv:" << ( patch->plane_valid ? "T" : "F" ) << "\n";
      text << traversabilityText( *patch ) << "\n";
      const double gamma =
          std::atan2( patch->origin.z() - entry.sensor_pos.z(),
                      ( patch->origin.head<2>() - entry.sensor_pos.head<2>() ).norm() );
      const double d_plane = patch->planeDistanceTo( entry.sensor_pos );
      text << "gamma:" << static_cast<int>( gamma * 180.0 / M_PI ) << "deg" << "|d_pl:" << d_plane
           << "m\n";
      text << "age:"
           << std::chrono::duration_cast<std::chrono::milliseconds>( entry.evicted_at -
                                                                     patch->creation_time )
                  .count()
           << "ms|d:" << ( patch->origin - entry.sensor_pos ).norm() << "m\n";
      text << "score:" << patch->score;
      marker.text = text.str();
      text_msg.markers.push_back( marker );
    }
  }

  //! Publishes a connection graph (edges + node spheres) over all non-ceiling patches — map
  //! patches and candidates together — to "~/connection_graph". An edge connects two patches the
  //! integrator considers connected via arePatchesConnected() (4-grid-adjacency plus boundary
  //! coarse-cell elevation overlap), so candidate-candidate, map-map and candidate-map links all
  //! appear. Edge colour encodes the pair: green=map/map, blue=candidate/candidate, yellow=mixed;
  //! node spheres are green for map patches, blue for candidates. Building the graph scans every
  //! patch and its neighbours, so it is skipped entirely while no subscriber is listening.
  void publishConnectionGraph(
      const std::vector<map_bag::integrators::wavefront::WavefrontMapData> &map_data,
      const std::string &frame )
  {
    auto &pub = getOrCreate<visualization_msgs::msg::MarkerArray>( "~/connection_graph" );
    if ( pub.get_subscription_count() == 0 )
      return;

    struct Node {
      const map_bag::integrators::wavefront::WavefrontPatch *patch;
      bool is_candidate;
    };

    std::vector<Node> nodes;
    for ( const auto &map : map_data ) {
      if ( !map.map )
        continue;
      for ( Eigen::Index row = 0; row < map.patches.rows(); ++row ) {
        for ( Eigen::Index col = 0; col < map.patches.cols(); ++col ) {
          const auto &patch = map.patches( row, col );
          if ( patch )
            nodes.push_back( Node{ patch.get(), false } );
        }
      }
    }
    for ( const auto &patch : last_candidates_ ) {
      if ( patch.ceilingProbability() <= 0.5f )
        nodes.push_back( Node{ &patch, true } );
    }

    // World index -> node positions; a vector handles a candidate and a map patch sharing an index
    // (same-index patches are never adjacent, so they yield no edge).
    std::unordered_map<map_bag::MapIndex, std::vector<int>> index_lookup;
    for ( int i = 0; i < static_cast<int>( nodes.size() ); ++i )
      index_lookup[nodes[i].patch->index].push_back( i );

    const auto map_color = makeColor( 0.2f, 1.0f, 0.2f );
    const auto candidate_color = makeColor( 0.2f, 0.4f, 1.0f );
    const auto cross_color = makeColor( 1.0f, 1.0f, 0.2f );

    const std::string &out_frame = frame.empty() ? frame_ : frame;
    const auto stamp = node_->now();

    visualization_msgs::msg::Marker edges;
    edges.ns = "edges";
    edges.id = 0;
    edges.header.frame_id = out_frame;
    edges.header.stamp = stamp;
    edges.type = visualization_msgs::msg::Marker::LINE_LIST;
    edges.action = visualization_msgs::msg::Marker::ADD;
    edges.pose.orientation.w = 1.0;
    edges.scale.x = 0.02;

    // Forward-only neighbour lookup so each undirected edge is emitted exactly once.
    for ( int i = 0; i < static_cast<int>( nodes.size() ); ++i ) {
      const Node &a = nodes[i];
      const map_bag::MapIndex neighbours[2] = {
          map_bag::MapIndex( a.patch->index.row + 1, a.patch->index.col ),
          map_bag::MapIndex( a.patch->index.row, a.patch->index.col + 1 ) };
      for ( const auto &neighbour_idx : neighbours ) {
        auto it = index_lookup.find( neighbour_idx );
        if ( it == index_lookup.end() )
          continue;
        for ( int j : it->second ) {
          const Node &b = nodes[j];
          if ( !a.patch->isConnectedTo( *b.patch, settings_ ) )
            continue;
          const auto &color = ( a.is_candidate == b.is_candidate )
                                  ? ( a.is_candidate ? candidate_color : map_color )
                                  : cross_color;
          addPoint( edges, a.patch->origin );
          addPoint( edges, b.patch->origin );
          edges.colors.push_back( color );
          edges.colors.push_back( color );
        }
      }
    }

    visualization_msgs::msg::Marker node_marker;
    node_marker.ns = "nodes";
    node_marker.id = 0;
    node_marker.header.frame_id = out_frame;
    node_marker.header.stamp = stamp;
    node_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    node_marker.action = visualization_msgs::msg::Marker::ADD;
    node_marker.pose.orientation.w = 1.0;
    node_marker.scale.x = node_marker.scale.y = node_marker.scale.z = 0.05;
    for ( const Node &n : nodes ) {
      addPoint( node_marker, n.patch->origin );
      node_marker.colors.push_back( n.is_candidate ? candidate_color : map_color );
    }

    visualization_msgs::msg::MarkerArray msg;
    // One DELETEALL clears every namespace on the topic. Giving it the "edges"/"nodes" ns would
    // share an (ns, id) pair with the ADD markers below, which RViz reports as a duplicate.
    msg.markers.push_back( makeDeleteAllMarker( "" ) );
    // RViz warns about LINE_LIST/SPHERE_LIST markers with no points; only add non-empty ones. The
    // DELETEALL above still clears a marker that was published before but is empty this cycle.
    if ( !edges.points.empty() )
      msg.markers.push_back( std::move( edges ) );
    if ( !node_marker.points.empty() )
      msg.markers.push_back( std::move( node_marker ) );
    pub.publish( msg );
  }

  //! One retained map creation: copies of the patches the map was built from, the connections
  //! between those patches and the transitions to the neighbouring maps.
  struct CreatedMapEntry {
    struct PatchSnapshot {
      map_bag::integrators::wavefront::WavefrontPatch patch;
      //! True for a patch adopted from a neighbouring map, false for a candidate patch.
      bool adopted;
    };

    struct Connection {
      Eigen::Vector3d from;
      Eigen::Vector3d to;
    };

    struct Transition {
      std::string target_map_id;
      //! Centre of the transition's source block in world coordinates.
      Eigen::Vector3d position;
    };

    std::string map_id;
    Eigen::Vector3d origin;
    map_bag::clock::time_point created_at;
    std::vector<PatchSnapshot> patches;
    std::vector<Connection> connections;
    std::vector<Transition> transitions;
  };

  static CreatedMapEntry
  makeCreatedMapEntry( const map_bag::integrators::wavefront::MapCreationInfo &info,
                       const map_bag::integrators::wavefront::WavefrontIntegratorSettings &settings )
  {
    const auto &map_data = info.map_data;
    CreatedMapEntry entry;
    entry.map_id = map_data.map->id();
    entry.origin = map_data.map->origin();
    entry.created_at = info.stamp;

    std::unordered_set<map_bag::MapIndex> adopted;
    for ( const auto &patch : info.connected_map_patches ) adopted.insert( patch->index );

    for ( Eigen::Index row = 0; row < map_data.patches.rows(); ++row ) {
      for ( Eigen::Index col = 0; col < map_data.patches.cols(); ++col ) {
        const auto &patch = map_data.patches( row, col );
        if ( !patch )
          continue;
        entry.patches.push_back( CreatedMapEntry::PatchSnapshot{
            *patch, adopted.find( patch->index ) != adopted.end() } );
        // Forward-only neighbour lookup so each undirected connection is emitted exactly once.
        const Eigen::Index neighbours[2][2] = { { row + 1, col }, { row, col + 1 } };
        for ( const auto &neighbour_index : neighbours ) {
          if ( neighbour_index[0] >= map_data.patches.rows() ||
               neighbour_index[1] >= map_data.patches.cols() )
            continue;
          const auto &neighbour = map_data.patches( neighbour_index[0], neighbour_index[1] );
          if ( !neighbour || !patch->isConnectedTo( *neighbour, settings ) )
            continue;
          entry.connections.push_back(
              CreatedMapEntry::Connection{ patch->origin, neighbour->origin } );
        }
      }
    }

    for ( const auto &transition : info.transitions ) {
      const auto &block = transition.source_block;
      const map_bag::MapIndex center( block.x0 + block.rows / 2, block.y0 + block.cols / 2 );
      const auto location = map_data.map->get2DLocationForIndex( center );
      entry.transitions.push_back( CreatedMapEntry::Transition{
          transition.target_map_id,
          Eigen::Vector3d( location.x(), location.y(), map_data.map->getPlaneZAt( location ) ) } );
    }
    return entry;
  }

  //! The patch state the connectivity checks are based on, see WavefrontPatch::isConnectedTo:
  //! grid index, plane z, percentage known, the patch-wide elevation range, the coarse cell
  //! traversability count and which patch sides have traversable connections at all.
  static std::string createdPatchText( const CreatedMapEntry::PatchSnapshot &snapshot )
  {
    namespace wavefront = map_bag::integrators::wavefront;
    const auto &patch = snapshot.patch;
    std::ostringstream text;
    text << ( snapshot.adopted ? "adopted" : "candidate" ) << "\n";
    text << "idx:" << patch.index.row << "/" << patch.index.col << "-";
    text << "z:" << std::fixed << std::setprecision( 2 ) << patch.origin.z() << "\n";
    text << "known:" << static_cast<int>( patch.percentage_known * 100.0f )
         << "%|pv:" << ( patch.plane_valid ? "T" : "F" ) << "\n";
    text << "min:" << patch.min << "/max:" << patch.max << "\n";
    text << traversabilityText( patch ) << "|sides:";
    const std::pair<int, const char *> sides[4] = { { wavefront::TraversabilityMatrix::Left, "L" },
                                                    { wavefront::TraversabilityMatrix::Right, "R" },
                                                    { wavefront::TraversabilityMatrix::Top, "T" },
                                                    { wavefront::TraversabilityMatrix::Bottom, "B" } };
    for ( const auto &[side, label] : sides )
      text << ( patch.traversability.hasConnections( side ) ? label : "-" );
    return text.str();
  }

  //! Publishes the retained map creations to "~/created_maps_info": one sphere per patch (blue for
  //! the candidates the map was created from, green for the patches adopted from neighbouring
  //! maps) with the patch state the connectivity is derived from as text, a line per connection
  //! between two of those patches, the patches' edge traversability and a line from the map origin
  //! to each transition block, labelled with the map it leads to.
  void publishCreatedMapMarkers()
  {
    auto &pub = getOrCreate<visualization_msgs::msg::MarkerArray>( "~/created_maps_info" );
    const auto stamp = node_->now();
    auto makeListMarker = [&]( const std::string &ns, int32_t type, double scale ) {
      visualization_msgs::msg::Marker marker;
      marker.ns = ns;
      marker.id = 0;
      marker.header.frame_id = frame_;
      marker.header.stamp = stamp;
      marker.type = type;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = marker.scale.y = marker.scale.z = scale;
      return marker;
    };
    auto nodes = makeListMarker( "patches", visualization_msgs::msg::Marker::SPHERE_LIST, 0.06 );
    auto connections =
        makeListMarker( "connections", visualization_msgs::msg::Marker::LINE_LIST, 0.02 );
    auto transitions =
        makeListMarker( "transitions", visualization_msgs::msg::Marker::LINE_LIST, 0.03 );

    const auto candidate_color = makeColor( 0.2f, 0.4f, 1.0f );
    const auto adopted_color = makeColor( 0.2f, 1.0f, 0.2f );
    const auto connection_color = makeColor( 0.2f, 1.0f, 1.0f );
    const auto transition_color = makeColor( 1.0f, 1.0f, 0.2f );

    visualization_msgs::msg::MarkerArray msg;
    // One DELETEALL clears every namespace on the topic. Giving it the namespace of one of the
    // markers below would share an (ns, id) pair with it, which RViz reports as a duplicate.
    msg.markers.push_back( makeDeleteAllMarker( "" ) );
    auto traversability = makeTraversabilityMarker( frame_ );
    traversability.header.stamp = stamp;
    const auto traversability_color = makeColor( 0.0f, 1.0f, 0.0f );
    int text_id = 0;
    for ( const auto &entry : created_history_ ) {
      int candidates = 0;
      for ( const auto &snapshot : entry.patches ) {
        addPoint( nodes, snapshot.patch.origin );
        nodes.colors.push_back( snapshot.adopted ? adopted_color : candidate_color );
        candidates += snapshot.adopted ? 0 : 1;
        auto text_marker = makeCreatedTextMarker( "patch_info", ++text_id, snapshot.patch.origin,
                                                  stamp, createdPatchText( snapshot ) );
        text_marker.color = snapshot.adopted ? adopted_color : candidate_color;
        msg.markers.push_back( std::move( text_marker ) );
        appendTraversabilityLines( snapshot.patch, created_bag_->resolution(), traversability_color,
                                   traversability );
      }
      for ( const auto &connection : entry.connections ) {
        addPoint( connections, connection.from );
        addPoint( connections, connection.to );
        connections.colors.push_back( connection_color );
        connections.colors.push_back( connection_color );
      }
      for ( const auto &transition : entry.transitions ) {
        addPoint( transitions, entry.origin );
        addPoint( transitions, transition.position );
        transitions.colors.push_back( transition_color );
        transitions.colors.push_back( transition_color );
        msg.markers.push_back( makeCreatedTextMarker( "transition_info", ++text_id,
                                                      transition.position, stamp,
                                                      "-> " + transition.target_map_id ) );
      }
      std::ostringstream text;
      text << "created " << entry.map_id << "\n";
      text << "patches:" << entry.patches.size() << "(cand:" << candidates
           << "|adopted:" << ( entry.patches.size() - candidates ) << ")\n";
      text << "conn:" << entry.connections.size() << "|trans:" << entry.transitions.size();
      // Raised above the patch texts, which sit at the same height over the patch the map origin
      // falls into.
      auto summary = makeCreatedTextMarker( "map_info", ++text_id, entry.origin, stamp, text.str() );
      summary.pose.position.z += kTextMarkerZOffset;
      msg.markers.push_back( std::move( summary ) );
    }
    // RViz warns about SPHERE_LIST/LINE_LIST markers with no points; the DELETEALL above still
    // clears markers that were published before but are empty now.
    for ( auto *marker : { &nodes, &connections, &transitions, &traversability } ) {
      if ( !marker->points.empty() )
        msg.markers.push_back( std::move( *marker ) );
    }
    pub.publish( msg );
  }

  visualization_msgs::msg::Marker makeCreatedTextMarker( const std::string &ns, int id,
                                                         const Eigen::Vector3d &position,
                                                         const rclcpp::Time &stamp,
                                                         const std::string &text ) const
  {
    visualization_msgs::msg::Marker marker;
    marker.ns = ns;
    marker.id = id;
    marker.header.frame_id = frame_;
    marker.header.stamp = stamp;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = position.x();
    marker.pose.position.y = position.y();
    marker.pose.position.z = position.z() + kTextMarkerZOffset;
    marker.pose.orientation.w = 1.0;
    marker.scale.z = 0.05;
    marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0f;
    marker.text = text;
    return marker;
  }

  struct SectionStats {
    size_t count = 0;
    double sum_us = 0;
    double sum_sq_us = 0;
    long min_us = std::numeric_limits<long>::max();
    long max_us = std::numeric_limits<long>::lowest();

    void update( long us )
    {
      ++count;
      sum_us += us;
      sum_sq_us += static_cast<double>( us ) * us;
      min_us = std::min( min_us, us );
      max_us = std::max( max_us, us );
    }

    double mean() const { return count ? sum_us / count : 0.0; }

    double stddev() const
    {
      if ( count < 2 )
        return 0.0;
      const double m = mean();
      return std::sqrt( std::max( 0.0, sum_sq_us / count - m * m ) );
    }
  };

  struct SectionEntry {
    std::string name;
    std::chrono::high_resolution_clock::time_point start;
    std::chrono::microseconds paused{ 0 };
    std::chrono::high_resolution_clock::time_point pause_start{};
    bool is_paused = false;
  };

  void pauseSections()
  {
    const auto now = std::chrono::high_resolution_clock::now();
    for ( auto &e : section_stack_ ) {
      if ( !e.is_paused ) {
        e.pause_start = now;
        e.is_paused = true;
      }
    }
  }

  void resumeSections()
  {
    const auto now = std::chrono::high_resolution_clock::now();
    for ( auto &e : section_stack_ ) {
      if ( e.is_paused ) {
        e.paused += std::chrono::duration_cast<std::chrono::microseconds>( now - e.pause_start );
        e.is_paused = false;
      }
    }
  }

  struct ScopedPause {
    WavefrontRosDebugLogger &logger;

    explicit ScopedPause( WavefrontRosDebugLogger &l ) : logger( l ) { logger.pauseSections(); }

    ~ScopedPause() { logger.resumeSections(); }
  };

  rclcpp::Node::SharedPtr node_;
  std::string frame_;
  map_bag::integrators::wavefront::WavefrontIntegratorSettings settings_;
  std::unordered_map<std::string, rclcpp::PublisherBase::SharedPtr> publishers_;
  //! Section timing bucketed per sensor: sensor name -> section name -> stats. The section tree
  //! (section_order_/section_depth_) is shared across sensors since it mirrors the call structure.
  std::unordered_map<std::string, std::unordered_map<std::string, SectionStats>> sensor_section_stats_;
  std::vector<std::string> sensor_order_;
  std::string current_sensor_;
  std::vector<std::string> section_order_;
  std::unordered_map<std::string, size_t> section_depth_;
  std::vector<SectionEntry> section_stack_;
  map_bag::clock::time_point last_stats_print_;
  map_bag::clock::time_point last_stamp_;
  Eigen::Vector3d last_sensor_pos_{ Eigen::Vector3d::Zero() };
  //! Copy of the candidate set from logCandidates, reused by publishConnectionGraph in the same
  //! cycle. Only filled while the connection graph has subscribers, see snapshotCandidates.
  std::vector<map_bag::integrators::wavefront::CandidatePatch> last_candidates_;
  //! Latest FOV marker per sensor, keyed by Sensor::name, republished together each integration.
  std::unordered_map<std::string, visualization_msgs::msg::Marker> sensor_fov_markers_;
  map_bag::MapBag::SharedPtr candidates_bag_;
  map_bag::MapBag::SharedPtr ceiling_bag_;
  map_bag::MapBag::SharedPtr evicted_bag_;
  map_bag::MapBag::SharedPtr created_bag_;
  map_bag_ros::MapBagPublisher::SharedPtr candidate_publisher_;
  map_bag_ros::MapBagPublisher::SharedPtr ceiling_publisher_;
  map_bag_ros::MapBagPublisher::SharedPtr evicted_publisher_;
  map_bag_ros::MapBagPublisher::SharedPtr created_publisher_;
  //! Map creations of the last kCreatedRetention seconds, oldest first, see pruneCreatedHistory.
  std::deque<CreatedMapEntry> created_history_;

  struct EvictedEntry {
    //! Owning copy taken at eviction time; the manager's slot is reused immediately afterwards.
    map_bag::integrators::wavefront::CandidatePatch::ConstSharedPtr patch;
    map_bag::clock::time_point evicted_at;
    Eigen::Vector3d sensor_pos{ Eigen::Vector3d::Zero() };
  };

  hector_math::RingBuffer<EvictedEntry, 200> evicted_history_;
};

} // namespace map_bag_ros::integrators

#endif // MAP_BAG_ROS_INTEGRATORS_WAVEFRONT_DEBUG_LOGGER_HPP
