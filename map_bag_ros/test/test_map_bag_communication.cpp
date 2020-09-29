//
// Created by Stefan Fabian on 28.12.20.
//
#include "eigen_tests.h"

#include "map_bag_ros/map_bag_publisher.hpp"
#include "map_bag_ros/map_bag_subscriber.hpp"

#include <map_bag/edit/map_bag_writer.hpp>
#include <map_bag/layers/writable_layer.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <utility>

using namespace map_bag;
using namespace map_bag_ros;
using namespace hector_math;

using namespace std::chrono_literals;
using steady_clock = std::chrono::steady_clock;

constexpr double kUnthrottledUpdates = 0.0;

//! @param duration Max time to wait
//! @returns True if pred returns true, false if duration expired without pred returning true.
bool waitFor( const rclcpp::Node::SharedPtr &node, const std::function<bool()> &pred,
              std::chrono::milliseconds timeout = 200ms )
{
  auto start = steady_clock::now();
  while ( steady_clock::now() - start < timeout ) {
    if ( pred() )
      return true;
    rclcpp::spin_some( node );
  }
  return pred();
}

bool containsEntryType( const map_bag_msgs::msg::MapBagUpdate &update, int type )
{
  return std::any_of( update.entries.begin(), update.entries.end(),
                      [type]( const auto &entry ) { return entry.type == type; } );
}

size_t countEntryType( const map_bag_msgs::msg::MapBagUpdate &update, int type )
{
  return std::count_if( update.entries.begin(), update.entries.end(),
                        [type]( const auto &entry ) { return entry.type == type; } );
}

TEST( MapBagCommunication, publishSubscribeMapBag )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_communication" );
  const auto NaN = map_bag::UnknownValue;
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  map_bag::map_id_t id_map0;
  map_bag::map_id_t id_map1;
  {
    GridMapf map( 3, 2 );
    // @formatter:off
    // clang-format off
    map << 10.0, 20.0,
           30.0, 30.0,
           40.0, 50.0;
    // @formatter:on
    // clang-format on
    auto map_ptr = std::make_shared<Map>( map, Vector3d{ 1.0, 0.1, 0.1 }, 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( map_ptr );
    id_map0 = map_ptr->id();
  }
  ASSERT_EQ( map_bag->size(), 1 );
  MapBagPublisher pub( *node, "test_map_bag", map_bag, { "elevation" }, {}, kUnthrottledUpdates );
  MapBagSubscriber sub( *node, "test_map_bag" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 200ms ) );
  MapBag::SharedPtr sub_map = sub.map();
  ASSERT_EQ( sub_map->size(), 1 );
  EXPECT_FLOAT_EQ( sub_map->resolution(), 0.05 );
  {
    GridMapf expected( 3, 2 );
    // @formatter:off
    // clang-format off
    expected << 10.0, 20.0,
                30.0, 30.0,
                40.0, 50.0;
    // @formatter:on
    // clang-format on
    EXPECT_TRUE(
        EIGEN_MATRIX_NEAR( sub_map->getMap( id_map0 )->elevationLayer()->data(), expected, 1E-6 ) );
  }

  // Add map
  {
    SCOPED_TRACE( "Add" );
    GridMapf map( 3, 2 );
    // @formatter:off
    // clang-format off
    map << 1.0, 2.0,
           3.0, 3.0,
           4.0, 5.0;
    // @formatter:on
    // clang-format on
    auto map_ptr = std::make_shared<Map>( map, Vector3d{ 1.0, 2.1, 0.5 }, 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    id_map1 = map_ptr->id();
    ASSERT_TRUE( waitFor( node, [&sub_map]() { return sub_map->size() == 2; }, 200ms ) );
    EXPECT_TRUE(
        EIGEN_MATRIX_NEAR( sub_map->getMap( id_map1 )->elevationLayer()->data(), map, 1E-6 ) );
    EXPECT_TRUE( EIGEN_VECTOR_NEAR( sub_map->getMap( id_map1 )->origin(), map_ptr->origin(), 1E-6 ) );
  }

  // Resize map
  {
    SCOPED_TRACE( "Resize" );
    Eigen::Index x0 = -2;
    Eigen::Index y0 = 1;
    auto writer = map_bag->lockForWrite();
    writer->getWriterForMap( id_map1 ).resizeToFit( x0, y0, 3, 3 );
    writer.reset();
    ASSERT_EQ( map_bag->getMap( id_map1 )->elevationLayer()->data().rows(), 5 );
    ASSERT_EQ( map_bag->getMap( id_map1 )->elevationLayer()->data().cols(), 4 );

    GridMapf expected( 5, 4 );
    // @formatter:off
    // clang-format off
    expected << NaN, NaN, NaN, NaN,
                NaN, NaN, NaN, NaN,
                1.0, 2.0, NaN, NaN,
                3.0, 3.0, NaN, NaN,
                4.0, 5.0, NaN, NaN;
    // @formatter:on
    // clang-format on
    EXPECT_TRUE(
        EIGEN_MATRIX_NEAR( map_bag->getMap( id_map1 )->elevationLayer()->data(), expected, 1E-6 ) );

    // Subscribed map
    ASSERT_TRUE( waitFor(
        node, [&]() { return sub_map->getMap( id_map1 )->elevationLayer()->rows() == 5; } ) );
    ASSERT_EQ( sub_map->getMap( id_map1 )->elevationLayer()->cols(), 4 );
    EXPECT_TRUE(
        EIGEN_MATRIX_NEAR( sub_map->getMap( id_map1 )->elevationLayer()->data(), expected, 1E-6 ) );
    EXPECT_TRUE( EIGEN_VECTOR_NEAR( sub_map->getMap( id_map1 )->origin(),
                                    map_bag->getMap( id_map1 )->origin(), 1E-6 ) );
  }

  // Update map
  {
    SCOPED_TRACE( "Update" );
    auto writer = map_bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map1 );
    map.getLayer( "elevation" ).block( 0, 2, 2, 2 ) << 1.0, 2.0, 3.0, 4.0;
    writer.reset();
    GridMapf expected( 5, 4 );
    // @formatter:off
    // clang-format off
    expected << NaN, NaN, 1.0, 2.0,
                NaN, NaN, 3.0, 4.0,
                1.0, 2.0, NaN, NaN,
                3.0, 3.0, NaN, NaN,
                4.0, 5.0, NaN, NaN;
    // @formatter:on
    // clang-format on
    EXPECT_TRUE(
        EIGEN_MATRIX_NEAR( map_bag->getMap( id_map1 )->elevationLayer()->data(), expected, 1E-6 ) );

    // Subscribed map
    ASSERT_TRUE( waitFor(
        node,
        [&]() {
          return !map_bag::IsUnknownValue( ( *sub_map->getMap( id_map1 )->elevationLayer() )( 0, 2 ) );
        },
        200ms ) );
    EXPECT_TRUE(
        EIGEN_MATRIX_NEAR( sub_map->getMap( id_map1 )->elevationLayer()->data(), expected, 1E-6 ) );
  }

  // Insert map
  {
    SCOPED_TRACE( "Add second" );
    GridMapf map( 3, 2 );
    // @formatter:off
    // clang-format off
    map << 8.0, 9.0,
           4.0, 4.0,
           7.0, 6.0;
    // @formatter:on
    // clang-format on
    auto map_ptr = std::make_shared<Map>( map, Vector3d{ 1.3, 3.7, 4.2 }, 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    ASSERT_TRUE( waitFor( node, [&sub_map]() { return sub_map->size() == 3; } ) );
    ASSERT_NE( sub_map->getMap( map_ptr->id() ), nullptr );
    EXPECT_TRUE( EIGEN_MATRIX_NEAR( sub_map->getMap( map_ptr->id() )->elevationLayer()->data(), map,
                                    1E-6 ) );
    EXPECT_TRUE( EIGEN_VECTOR_NEAR( sub_map->getMap( map_ptr->id() )->origin(),
                                    map_bag->getMap( map_ptr->id() )->origin(), 1E-6 ) );
    EXPECT_TRUE(
        EIGEN_VECTOR_NEAR( sub_map->getMap( map_ptr->id() )->origin(), map_ptr->origin(), 1E-6 ) );
  }

  // Delete map
  {
    SCOPED_TRACE( "Delete" );
    auto writer = map_bag->lockForWrite();
    writer->removeMap( id_map0 );
    writer.reset();
    ASSERT_TRUE( waitFor( node, [&sub_map]() { return sub_map->size() == 2; } ) );
  }
}

TEST( MapBagCommunication, mergePreservesSubscriberExtraLayer )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_merge" );
  const auto NaN = map_bag::UnknownValue;
  auto pub_bag = std::make_shared<MapBag>( 0.05 );

  map_bag::map_id_t id_a;
  map_bag::map_id_t id_b;
  {
    GridMapf a_elev( 2, 2 );
    a_elev << 1.0, 2.0, 3.0, 4.0;
    auto a = std::make_shared<Map>( a_elev, Vector3d::Zero(), 0.05 );
    GridMapf b_elev( 2, 2 );
    b_elev << 5.0, 6.0, 7.0, 8.0;
    // b sits two columns (2 * resolution in y) to the +y side of a, so it lands in a's grown columns.
    auto b = std::make_shared<Map>( b_elev, Vector3d{ 0.0, 0.1, 0.0 }, 0.05 );
    auto writer = pub_bag->lockForWrite();
    writer->addMap( a );
    writer->addMap( b );
    id_a = a->id();
    id_b = b->id();
  }

  MapBagPublisher pub( *node, "test_merge", pub_bag, { "elevation" }, {}, kUnthrottledUpdates );

  // Capture the raw update stream to assert the merge is announced as a MAP_MERGED, not a deletion.
  std::vector<map_bag_msgs::msg::MapBagUpdate> received_updates;
  auto update_sub = node->create_subscription<map_bag_msgs::msg::MapBagUpdate>(
      "test_merge/update", rclcpp::QoS( 50 ).reliable(),
      [&received_updates]( const map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr &msg ) {
        received_updates.push_back( *msg );
      } );

  MapBagSubscriber sub( *node, "test_merge" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 200ms ) );
  MapBag::SharedPtr sub_map = sub.map();
  ASSERT_TRUE( waitFor( node, [&sub_map]() { return sub_map->size() == 2; } ) );

  // The subscriber maintains an extra writable layer the publisher never sends, populated for b.
  sub_map->addLayer( std::make_shared<map_bag::WritableMapBagLayer>( "extra", NaN ) );
  {
    auto writer = sub_map->lockForWrite();
    writer->getWriterForMap( id_b ).getLayer( "extra" ).block( 0, 0, 2, 2 ) << 50.0, 60.0, 70.0, 80.0;
  }
  received_updates.clear();

  // Merge b into a on the publisher exactly as the integrator does: mergeMap grows a, folds b in
  // and records the merge.
  {
    auto writer = pub_bag->lockForWrite();
    writer->mergeMap( pub_bag->getMap( id_a ), pub_bag->getMap( id_b ) );
  }

  // The subscriber drops b and grows a to the merged size.
  ASSERT_TRUE( waitFor( node, [&sub_map]() { return sub_map->size() == 1; } ) );
  ASSERT_TRUE( sub_map->hasMap( id_a ) );
  ASSERT_FALSE( sub_map->hasMap( id_b ) );
  auto merged = sub_map->getMap( id_a );
  ASSERT_EQ( merged->elevationLayer()->rows(), 2 );
  ASSERT_EQ( merged->elevationLayer()->cols(), 4 );

  // Elevation is reconstructed: a's own cells kept, b's folded into the grown region.
  GridMapf expected_elevation( 2, 4 );
  // @formatter:off
  // clang-format off
  expected_elevation << 1.0, 2.0, 5.0, 6.0,
                        3.0, 4.0, 7.0, 8.0;
  // @formatter:on
  // clang-format on
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( merged->elevationLayer()->data(), expected_elevation, 1E-6 ) );

  // The subscriber's private extra layer survived the merge: b's values landed in the merged region.
  auto extra = merged->getLayerAs<map_bag::MapLayer>( "extra" )->data();
  ASSERT_EQ( extra.cols(), 4 );
  GridMapf expected_extra( 2, 2 );
  expected_extra << 50.0, 60.0, 70.0, 80.0;
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( extra.block( 0, 2, 2, 2 ), expected_extra, 1E-6 ) );

  // The merge reached the wire as a single MAP_MERGED, with no deletion of b.
  bool saw_merge =
      std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
        return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_MERGED );
      } );
  size_t deletes = 0;
  for ( const auto &msg : received_updates )
    deletes += countEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_DELETED );
  EXPECT_TRUE( saw_merge );
  EXPECT_EQ( deletes, 0u );
}

// A merge freezes the maps it touches. When a post-merge change to the target is throttled into the
// same published message as the merge, the subscriber must commit the merge before applying that
// change (the map is frozen, and a recorded merge's placement would go stale under a resize). It
// does so by reopening the writer at the frozen-map boundary, so the merge is announced at its true
// geometry and the trailing change applies to an editable map.
TEST( MapBagCommunication, throttledMergeThenChangeReopensWriter )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_merge_then_change" );
  const auto NaN = map_bag::UnknownValue;
  auto pub_bag = std::make_shared<MapBag>( 0.05 );

  map_bag::map_id_t id_a;
  map_bag::map_id_t id_b;
  {
    GridMapf a_elev( 2, 2 );
    a_elev << 1.0, 2.0, 3.0, 4.0;
    auto a = std::make_shared<Map>( a_elev, Vector3d::Zero(), 0.05 );
    GridMapf b_elev( 2, 2 );
    b_elev << 5.0, 6.0, 7.0, 8.0;
    // b sits two columns to the +y side of a, landing in a's grown columns on merge.
    auto b = std::make_shared<Map>( b_elev, Vector3d{ 0.0, 0.1, 0.0 }, 0.05 );
    auto writer = pub_bag->lockForWrite();
    writer->addMap( a );
    writer->addMap( b );
    id_a = a->id();
    id_b = b->id();
  }

  // Throttled so the merge and the following resize coalesce into a single published message.
  MapBagPublisher pub( *node, "test_merge_change", pub_bag, { "elevation" }, {}, 1.0 );

  std::vector<map_bag_msgs::msg::MapBagUpdate> received_updates;
  auto update_sub = node->create_subscription<map_bag_msgs::msg::MapBagUpdate>(
      "test_merge_change/update", rclcpp::QoS( 50 ).reliable(),
      [&received_updates]( const map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr &msg ) {
        received_updates.push_back( *msg );
      } );

  MapBagSubscriber sub( *node, "test_merge_change" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 500ms ) );
  MapBag::SharedPtr sub_map = sub.map();
  ASSERT_TRUE( waitFor( node, [&sub_map]() { return sub_map->size() == 2; } ) );

  // The subscriber maintains an extra writable layer the publisher never sends, populated for b. It is
  // folded into the target via the merge's placement/mask, so a stale placement would misplace it.
  sub_map->addLayer( std::make_shared<map_bag::WritableMapBagLayer>( "extra", NaN ) );
  {
    auto writer = sub_map->lockForWrite();
    writer->getWriterForMap( id_b ).getLayer( "extra" ).block( 0, 0, 2, 2 ) << 50.0, 60.0, 70.0, 80.0;
  }

  // A downstream consumer mirrors the merge from the subscriber's own bag. Capture the announced
  // placement and the target geometry at announcement time: the merge must be announced before the
  // resize shifts the target, i.e. while it is still 2x4 with the source at column 2.
  std::vector<map_bag::MapIndex> announced_placements;
  std::vector<Eigen::Index> announced_target_rows;
  auto merge_sub =
      sub_map->registerMapMergeCallback( [&]( const map_bag::MapMergeInformation &info ) {
        announced_placements.push_back( info.placement );
        announced_target_rows.push_back( info.target->elevationLayer()->rows() );
      } );

  // Anchor the throttle window: publish one change and wait for it. Without a recent publish the
  // next update would flush immediately, splitting the merge and the resize into separate messages.
  {
    auto writer = pub_bag->lockForWrite();
    writer->getWriterForMap( id_a ).getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 1.0;
  }
  ASSERT_TRUE( waitFor( node, [&received_updates]() {
    return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
      return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
    } );
  } ) );
  received_updates.clear();

  // Scope 1: merge b into a (grows a to 2x4, freezes it). Scope 2: a is reopened, grow it two rows on
  // the low side and write into the new area. Within the throttle window both buffer into one message.
  {
    auto writer = pub_bag->lockForWrite();
    writer->mergeMap( pub_bag->getMap( id_a ), pub_bag->getMap( id_b ) );
  }
  {
    auto writer = pub_bag->lockForWrite();
    auto &mw = writer->getWriterForMap( id_a );
    Eigen::Index x0 = -2;
    Eigen::Index y0 = 0;
    mw.resizeToFit( x0, y0, 2, 4 );
    mw.getLayer( "elevation" ).block( x0, y0, 2, 4 ) << 91.0, 92.0, 93.0, 94.0, 95.0, 96.0, 97.0,
        98.0;
  }

  // The subscriber must stay healthy (no throw escaping the executor) and apply the whole sequence.
  ASSERT_TRUE( waitFor(
      node,
      [&]() {
        return sub_map->size() == 1 && sub_map->hasMap( id_a ) &&
               sub_map->getMap( id_a )->elevationLayer()->rows() == 4;
      },
      1500ms ) );
  EXPECT_EQ( sub.status(), MapBagSubscriber::Status::OK );

  // Validity guard: the merge and the post-merge resize must actually have shared one message, else
  // this exercises two independent scopes and not the frozen-map-reopen path. Find the message with
  // the merge and confirm it also carries a MAP_CHANGED for the target after the merge entry.
  auto merge_msg =
      std::find_if( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
        return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_MERGED );
      } );
  ASSERT_NE( merge_msg, received_updates.end() );
  const auto &entries = merge_msg->entries;
  auto merge_it = std::find_if( entries.begin(), entries.end(), []( const auto &e ) {
    return e.type == map_bag_msgs::msg::MapBagUpdateEntry::MAP_MERGED;
  } );
  bool change_after_merge = std::any_of( merge_it, entries.end(), [&]( const auto &e ) {
    return e.type == map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED && e.map.id == id_a;
  } );
  ASSERT_TRUE( change_after_merge )
      << "Test setup failed to coalesce the merge and the post-merge change into one message.";
  ASSERT_FALSE( sub_map->hasMap( id_b ) );
  auto merged = sub_map->getMap( id_a );
  ASSERT_EQ( merged->elevationLayer()->cols(), 4 );

  // a's own cells kept, b folded into the grown columns, then both shifted down by the later resize
  // whose new rows hold 91..98.
  GridMapf expected_elevation( 4, 4 );
  // @formatter:off
  // clang-format off
  expected_elevation << 91.0, 92.0, 93.0, 94.0,
                        95.0, 96.0, 97.0, 98.0,
                         1.0,  2.0,  5.0,  6.0,
                         3.0,  4.0,  7.0,  8.0;
  // @formatter:on
  // clang-format on
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( merged->elevationLayer()->data(), expected_elevation, 1E-6 ) );

  // The subscriber's private extra layer landed in the merged columns and shifted down with the
  // rest; a stale placement would have left it in the wrong rows.
  auto extra = merged->getLayerAs<map_bag::MapLayer>( "extra" )->data();
  ASSERT_EQ( extra.rows(), 4 );
  ASSERT_EQ( extra.cols(), 4 );
  GridMapf expected_extra( 2, 2 );
  expected_extra << 50.0, 60.0, 70.0, 80.0;
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( extra.block( 2, 2, 2, 2 ), expected_extra, 1E-6 ) );

  // The merge was announced exactly once, at its recorded placement and against the pre-resize
  // (2-row) target - proving the writer was committed at the merge before the resize grew it.
  ASSERT_EQ( announced_placements.size(), 1u );
  EXPECT_EQ( announced_placements.front().row, 0 );
  EXPECT_EQ( announced_placements.front().col, 2 );
  EXPECT_EQ( announced_target_rows.front(), 2 );
}

TEST( MapBagCommunication, throttlesAndCombinesUpdates )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_throttled_updates" );
  auto bag = std::make_shared<MapBag>( 0.05 );
  MapBagPublisher pub( *node, "test_throttle", bag, { "elevation" }, {}, 1.0 );

  std::vector<map_bag_msgs::msg::MapBagUpdate> received_updates;
  auto update_sub = node->create_subscription<map_bag_msgs::msg::MapBagUpdate>(
      "test_throttle/update", rclcpp::QoS( 50 ).reliable(),
      [&received_updates]( const map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr &msg ) {
        received_updates.push_back( *msg );
      } );

  waitFor( node, [&received_updates]() { return !received_updates.empty(); }, 200ms );
  received_updates.clear();

  map_bag::map_id_t id_map;
  {
    GridMapf map( 2, 2 );
    map << 0.0f, 0.0f, 0.0f, 0.0f;
    auto map_ptr = std::make_shared<Map>( map, Vector3d::Zero(), 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    id_map = map_ptr->id();
  }

  {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map );
    map.getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 1.0f;
  }
  {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map );
    map.getLayer( "elevation" ).block( 0, 1, 1, 1 ) << 2.0f;
  }

  ASSERT_TRUE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CREATED );
        } );
      },
      200ms ) );
  EXPECT_FALSE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
        } );
      },
      300ms ) );

  ASSERT_TRUE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
        } );
      },
      1500ms ) );

  std::vector<map_bag_msgs::msg::MapBagUpdate> map_changed_updates;
  std::copy_if( received_updates.begin(), received_updates.end(),
                std::back_inserter( map_changed_updates ), []( const auto &msg ) {
                  return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
                } );
  ASSERT_EQ( map_changed_updates.size(), 1 );
  ASSERT_EQ( map_changed_updates.front().entries.size(), 1 );
  EXPECT_EQ( map_changed_updates.front().entries[0].type,
             map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
  ASSERT_EQ( map_changed_updates.front().entries[0].map.layers.size(), 1 );
  const auto &layer = map_changed_updates.front().entries[0].map.layers.front();
  EXPECT_EQ( layer.update_offset_row, 0 );
  EXPECT_EQ( layer.update_offset_col, 0 );
  EXPECT_EQ( layer.rows, 1 );
  EXPECT_EQ( layer.cols, 2 );
}

TEST( MapBagCommunication, throttledDistantUpdatesStaySeparate )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_throttled_distant_updates" );
  auto bag = std::make_shared<MapBag>( 0.05 );
  MapBagPublisher pub( *node, "test_throttle_distant", bag, { "elevation" }, {}, 1.0 );

  std::vector<map_bag_msgs::msg::MapBagUpdate> received_updates;
  auto update_sub = node->create_subscription<map_bag_msgs::msg::MapBagUpdate>(
      "test_throttle_distant/update", rclcpp::QoS( 50 ).reliable(),
      [&received_updates]( const map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr &msg ) {
        received_updates.push_back( *msg );
      } );

  waitFor( node, [&received_updates]() { return !received_updates.empty(); }, 200ms );
  received_updates.clear();

  map_bag::map_id_t id_map;
  {
    // Large enough that the union of the two corner updates outweighs two separate entries
    // including their per-entry overhead.
    GridMapf map = GridMapf::Zero( 8, 8 );
    auto map_ptr = std::make_shared<Map>( map, Vector3d::Zero(), 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    id_map = map_ptr->id();
  }

  {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map );
    map.getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 1.0f;
  }
  {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map );
    map.getLayer( "elevation" ).block( 7, 7, 1, 1 ) << 2.0f;
  }

  ASSERT_TRUE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CREATED );
        } );
      },
      200ms ) );
  EXPECT_FALSE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
        } );
      },
      300ms ) );

  ASSERT_TRUE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
        } );
      },
      1500ms ) );

  std::vector<map_bag_msgs::msg::MapBagUpdate> map_changed_updates;
  std::copy_if( received_updates.begin(), received_updates.end(),
                std::back_inserter( map_changed_updates ), []( const auto &msg ) {
                  return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
                } );
  ASSERT_EQ( map_changed_updates.size(), 1 );
  ASSERT_EQ( map_changed_updates.front().entries.size(), 2 );
  for ( const auto &entry : map_changed_updates.front().entries ) {
    ASSERT_EQ( entry.type, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
    ASSERT_EQ( entry.map.layers.size(), 1 );
    EXPECT_EQ( entry.map.layers.front().rows, 1 );
    EXPECT_EQ( entry.map.layers.front().cols, 1 );
  }
}

TEST( MapBagCommunication, throttledClearCreateAndChangesAreCoalesced )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_throttled_clear_create" );
  auto bag = std::make_shared<MapBag>( 0.05 );
  MapBagPublisher pub( *node, "test_throttle_clear", bag, { "elevation" }, {}, 1.0 );
  MapBagSubscriber sub( *node, "test_throttle_clear" );

  std::vector<map_bag_msgs::msg::MapBagUpdate> received_updates;
  auto update_sub = node->create_subscription<map_bag_msgs::msg::MapBagUpdate>(
      "test_throttle_clear/update", rclcpp::QoS( 50 ).reliable(),
      [&received_updates]( const map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr &msg ) {
        received_updates.push_back( *msg );
      } );

  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 200ms ) );
  MapBag::SharedPtr sub_map = sub.map();
  {
    GridMapf map( 2, 2 );
    map << 0.0f, 0.0f, 0.0f, 0.0f;
    auto map_ptr = std::make_shared<Map>( map, Vector3d::Zero(), 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
  }
  ASSERT_TRUE( waitFor(
      node,
      [&]() {
        return sub_map->size() == 1 &&
               std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
                 return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CREATED );
               } );
      },
      500ms ) );
  received_updates.clear();

  for ( int i = 0; i < 4; ++i ) {
    auto writer = bag->lockForWrite();
    writer->clear();
  }

  map_bag::map_id_t id_map;
  {
    GridMapf map( 2, 2 );
    map << 0.0f, 0.0f, 0.0f, 0.0f;
    auto map_ptr = std::make_shared<Map>( map, Vector3d::Zero(), 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    id_map = map_ptr->id();
  }

  const std::array<std::pair<int, int>, 4> cells{ { { 0, 0 }, { 0, 1 }, { 1, 0 }, { 1, 1 } } };
  for ( size_t i = 0; i < cells.size(); ++i ) {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map );
    map.getLayer( "elevation" ).block( cells[i].first, cells[i].second, 1, 1 )
        << static_cast<float>( i + 1 );
  }

  ASSERT_TRUE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_BAG_CLEARED );
        } );
      },
      1500ms ) );

  std::vector<map_bag_msgs::msg::MapBagUpdate> reset_updates;
  std::copy_if( received_updates.begin(), received_updates.end(),
                std::back_inserter( reset_updates ), []( const auto &msg ) {
                  return containsEntryType( msg,
                                            map_bag_msgs::msg::MapBagUpdateEntry::MAP_BAG_CLEARED );
                } );
  ASSERT_EQ( reset_updates.size(), 1 );
  const auto &update = reset_updates.front();
  EXPECT_EQ( countEntryType( update, map_bag_msgs::msg::MapBagUpdateEntry::MAP_BAG_CLEARED ), 1 );
  EXPECT_EQ( countEntryType( update, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CREATED ), 1 );
  EXPECT_EQ( countEntryType( update, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED ), 0 );
  ASSERT_EQ( update.entries.size(), 2 );

  ASSERT_TRUE(
      waitFor( node, [&]() { return sub_map->size() == 1 && sub_map->hasMap( id_map ); }, 500ms ) );
  GridMapf expected( 2, 2 );
  expected << 1.0f, 2.0f, 3.0f, 4.0f;
  EXPECT_TRUE(
      EIGEN_MATRIX_NEAR( sub_map->getMap( id_map )->elevationLayer()->data(), expected, 1E-6 ) );
}

TEST( MapBagCommunication, consecutiveIndicesWhenCreateAndDeleteCancelOut )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_create_delete_cancel" );
  auto bag = std::make_shared<MapBag>( 0.05 );
  MapBagPublisher pub( *node, "test_cancel", bag, { "elevation" }, {}, 1.0 );
  MapBagSubscriber sub( *node, "test_cancel" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 200ms ) );

  std::vector<map_bag_msgs::msg::MapBagUpdate> received_updates;
  auto update_sub = node->create_subscription<map_bag_msgs::msg::MapBagUpdate>(
      "test_cancel/update", rclcpp::QoS( 50 ).reliable(),
      [&received_updates]( const map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr &msg ) {
        received_updates.push_back( *msg );
      } );

  map_bag::map_id_t id_map_a;
  {
    GridMapf map = GridMapf::Zero( 2, 2 );
    auto map_ptr = std::make_shared<Map>( map, Vector3d::Zero(), 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    id_map_a = map_ptr->id();
  }
  ASSERT_TRUE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CREATED );
        } );
      },
      200ms ) );

  // Create and delete a map within the throttle window; the queued entries cancel out and no
  // message may be published for them, but the update indices must stay consecutive.
  map_bag::map_id_t id_map_b;
  {
    GridMapf map = GridMapf::Zero( 2, 2 );
    auto map_ptr = std::make_shared<Map>( map, Vector3d::Zero(), 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    id_map_b = map_ptr->id();
  }
  {
    auto writer = bag->lockForWrite();
    writer->removeMap( id_map_b );
  }
  {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map_a );
    map.getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 1.0f;
  }

  ASSERT_TRUE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
        } );
      },
      1500ms ) );

  std::vector<int64_t> indices;
  for ( const auto &update : received_updates ) indices.push_back( update.update_index );
  std::sort( indices.begin(), indices.end() );
  for ( size_t i = 1; i < indices.size(); ++i ) {
    EXPECT_EQ( indices[i], indices[i - 1] + 1 )
        << "Update indices must be consecutive, otherwise subscribers reload the full map.";
  }

  // Subscriber must have applied the change without needing a full reload.
  MapBag::SharedPtr sub_map = sub.map();
  ASSERT_TRUE( waitFor(
      node,
      [&]() {
        return sub_map->hasMap( id_map_a ) &&
               ( *sub_map->getMap( id_map_a )->elevationLayer() )( 0, 0 ) == 1.0f;
      },
      500ms ) );
  EXPECT_FALSE( sub_map->hasMap( id_map_b ) );
}

TEST( MapBagCommunication, newSubscriberDuringPendingUpdatesGetsLaterChanges )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_late_subscriber" );
  auto bag = std::make_shared<MapBag>( 0.05 );
  MapBagPublisher pub( *node, "test_late_sub", bag, { "elevation" }, {}, 1.0 );

  map_bag::map_id_t id_map;
  {
    GridMapf map = GridMapf::Zero( 2, 2 );
    auto map_ptr = std::make_shared<Map>( map, Vector3d::Zero(), 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    id_map = map_ptr->id();
  }
  // Queued due to the rate limit, still pending when the subscriber requests the map bag.
  {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map );
    map.getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 1.0f;
  }

  MapBagSubscriber sub( *node, "test_late_sub" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 500ms ) );
  MapBag::SharedPtr sub_map = sub.map();
  ASSERT_TRUE( sub_map->hasMap( id_map ) );
  EXPECT_EQ( ( *sub_map->getMap( id_map )->elevationLayer() )( 0, 0 ), 1.0f );

  // A change after the snapshot must reach the new subscriber and not be coalesced into a
  // pending message it considers already seen.
  {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map );
    map.getLayer( "elevation" ).block( 1, 1, 1, 1 ) << 2.0f;
  }
  EXPECT_TRUE( waitFor(
      node, [&]() { return ( *sub_map->getMap( id_map )->elevationLayer() )( 1, 1 ) == 2.0f; },
      1500ms ) );
}

TEST( MapBagCommunication, throttledResizeAndChangesMerge )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_throttled_resize_merge" );
  auto bag = std::make_shared<MapBag>( 0.05 );
  MapBagPublisher pub( *node, "test_resize_merge", bag, { "elevation" }, {}, 1.0 );
  MapBagSubscriber sub( *node, "test_resize_merge" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 200ms ) );
  MapBag::SharedPtr sub_map = sub.map();

  std::vector<map_bag_msgs::msg::MapBagUpdate> received_updates;
  auto update_sub = node->create_subscription<map_bag_msgs::msg::MapBagUpdate>(
      "test_resize_merge/update", rclcpp::QoS( 50 ).reliable(),
      [&received_updates]( const map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr &msg ) {
        received_updates.push_back( *msg );
      } );

  map_bag::map_id_t id_map;
  {
    GridMapf map = GridMapf::Zero( 2, 2 );
    auto map_ptr = std::make_shared<Map>( map, Vector3d::Zero(), 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    id_map = map_ptr->id();
  }
  ASSERT_TRUE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CREATED );
        } );
      },
      200ms ) );
  received_updates.clear();

  // Change before the grow, then grow the map and write into the new area. Since grows are
  // grow-only, the two pending changes compose into a single entry with the combined resize.
  {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map );
    map.getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 1.0f;
  }
  {
    auto writer = bag->lockForWrite();
    auto &map = writer->getWriterForMap( id_map );
    Eigen::Index x0 = -2;
    Eigen::Index y0 = 0;
    map.resizeToFit( x0, y0, 2, 2 );
    map.getLayer( "elevation" ).block( x0, y0, 2, 2 ) << 5.0f, 6.0f, 7.0f, 8.0f;
  }

  ASSERT_TRUE( waitFor(
      node,
      [&received_updates]() {
        return std::any_of( received_updates.begin(), received_updates.end(), []( const auto &msg ) {
          return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
        } );
      },
      1500ms ) );

  std::vector<map_bag_msgs::msg::MapBagUpdate> map_changed_updates;
  std::copy_if( received_updates.begin(), received_updates.end(),
                std::back_inserter( map_changed_updates ), []( const auto &msg ) {
                  return containsEntryType( msg, map_bag_msgs::msg::MapBagUpdateEntry::MAP_CHANGED );
                } );
  ASSERT_EQ( map_changed_updates.size(), 1 );
  ASSERT_EQ( map_changed_updates.front().entries.size(), 1 );
  const auto &entry = map_changed_updates.front().entries.front();
  EXPECT_EQ( entry.row_offset, 2 );
  EXPECT_EQ( entry.col_offset, 0 );
  EXPECT_EQ( entry.new_rows, 4 );
  EXPECT_EQ( entry.new_cols, 2 );

  GridMapf expected( 4, 2 );
  // @formatter:off
  // clang-format off
  expected << 5.0f, 6.0f,
              7.0f, 8.0f,
              1.0f, 0.0f,
              0.0f, 0.0f;
  // @formatter:on
  // clang-format on
  ASSERT_TRUE( waitFor(
      node, [&]() { return sub_map->getMap( id_map )->elevationLayer()->rows() == 4; }, 500ms ) );
  EXPECT_TRUE(
      EIGEN_MATRIX_NEAR( sub_map->getMap( id_map )->elevationLayer()->data(), expected, 1E-6 ) );
}

TEST( MapBagCommunication, publishSubscribeCompressedZstd )
{
  using map_bag::compression::CompressionConfig;
  using map_bag::compression::CompressionMethod;
  using map_bag_ros::message_conversions::CompressionSettings;

  auto node = std::make_shared<rclcpp::Node>( "test_compressed_zstd" );
  const auto NaN = map_bag::UnknownValue;
  const float accuracy = 0.01f;

  auto bag = std::make_shared<MapBag>( 0.05 );
  map_bag::map_id_t id_map;
  {
    GridMapf map( 4, 3 );
    // @formatter:off
    // clang-format off
    map << 1.23f, 4.56f, 7.89f,
           NaN,   2.34f, 5.67f,
           8.90f, NaN,   3.45f,
           6.78f, 9.01f, NaN;
    // @formatter:on
    // clang-format on
    auto map_ptr = std::make_shared<Map>( map, Vector3d{ 1.0, 2.0, 0.5 }, 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    id_map = map_ptr->id();
  }

  CompressionSettings compression;
  compression.default_config = CompressionConfig{ CompressionMethod::RawZstd, accuracy };

  MapBagPublisher pub( *node, "test_zstd", bag, { "elevation" }, compression, kUnthrottledUpdates );
  MapBagSubscriber sub( *node, "test_zstd" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 500ms ) );

  MapBag::SharedPtr sub_map = sub.map();
  ASSERT_EQ( sub_map->size(), 1 );
  {
    GridMapf expected( 4, 3 );
    // @formatter:off
    // clang-format off
    expected << 1.23f, 4.56f, 7.89f,
                NaN,   2.34f, 5.67f,
                8.90f, NaN,   3.45f,
                6.78f, 9.01f, NaN;
    // @formatter:on
    // clang-format on
    EXPECT_TRUE( EIGEN_MATRIX_NEAR( sub_map->getMap( id_map )->elevationLayer()->data(), expected,
                                    accuracy ) );
  }

  // Update map (incremental compressed update)
  {
    SCOPED_TRACE( "Zstd Update" );
    auto writer = bag->lockForWrite();
    auto &mw = writer->getWriterForMap( id_map );
    mw.getLayer( "elevation" ).block( 0, 0, 2, 2 ) << 11.11f, 22.22f, 33.33f, 44.44f;
    writer.reset();

    ASSERT_TRUE( waitFor(
        node,
        [&]() {
          float v = ( *sub_map->getMap( id_map )->elevationLayer() )( 0, 0 );
          return map_bag::IsKnownValue( v ) && std::abs( v - 11.11f ) < accuracy;
        },
        500ms ) );

    GridMapf expected( 4, 3 );
    // @formatter:off
    // clang-format off
    expected << 11.11f, 22.22f, 7.89f,
                33.33f, 44.44f, 5.67f,
                8.90f,  NaN,    3.45f,
                6.78f,  9.01f,  NaN;
    // @formatter:on
    // clang-format on
    EXPECT_TRUE( EIGEN_MATRIX_NEAR( sub_map->getMap( id_map )->elevationLayer()->data(), expected,
                                    accuracy ) );
  }
}

TEST( MapBagCommunication, publishSubscribeCompressedPredictive )
{
  using map_bag::compression::CompressionConfig;
  using map_bag::compression::CompressionMethod;
  using map_bag_ros::message_conversions::CompressionSettings;

  auto node = std::make_shared<rclcpp::Node>( "test_compressed_predictive" );
  const auto NaN = map_bag::UnknownValue;
  const float accuracy = 0.001f;

  auto bag = std::make_shared<MapBag>( 0.05 );
  map_bag::map_id_t id_map;
  {
    GridMapf map( 4, 3 );
    // @formatter:off
    // clang-format off
    map << 1.234f, 4.567f, 7.890f,
           NaN,    2.345f, 5.678f,
           8.901f, NaN,    3.456f,
           6.789f, 9.012f, NaN;
    // @formatter:on
    // clang-format on
    auto map_ptr = std::make_shared<Map>( map, Vector3d{ 2.0, 3.0, 1.0 }, 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    id_map = map_ptr->id();
  }

  CompressionSettings compression;
  compression.default_config =
      CompressionConfig{ CompressionMethod::PredictiveQuantisation, accuracy };

  MapBagPublisher pub( *node, "test_pred", bag, { "elevation" }, compression, kUnthrottledUpdates );
  MapBagSubscriber sub( *node, "test_pred" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 500ms ) );

  MapBag::SharedPtr sub_map = sub.map();
  ASSERT_EQ( sub_map->size(), 1 );
  {
    GridMapf expected( 4, 3 );
    // @formatter:off
    // clang-format off
    expected << 1.234f, 4.567f, 7.890f,
                NaN,    2.345f, 5.678f,
                8.901f, NaN,    3.456f,
                6.789f, 9.012f, NaN;
    // @formatter:on
    // clang-format on
    EXPECT_TRUE( EIGEN_MATRIX_NEAR( sub_map->getMap( id_map )->elevationLayer()->data(), expected,
                                    accuracy ) );
  }

  // Add a new map (tests MAP_CREATED with compression)
  {
    SCOPED_TRACE( "Predictive Add" );
    GridMapf map( 3, 2 );
    // @formatter:off
    // clang-format off
    map << 10.5f, 20.3f,
           NaN,   30.7f,
           40.1f, 50.9f;
    // @formatter:on
    // clang-format on
    auto map_ptr = std::make_shared<Map>( map, Vector3d{ 5.0, 6.0, 2.0 }, 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    ASSERT_TRUE( waitFor( node, [&sub_map]() { return sub_map->size() == 2; }, 500ms ) );
    EXPECT_TRUE( EIGEN_MATRIX_NEAR( sub_map->getMap( map_ptr->id() )->elevationLayer()->data(), map,
                                    accuracy ) );
  }

  // Update map (incremental compressed update)
  {
    SCOPED_TRACE( "Predictive Update" );
    auto writer = bag->lockForWrite();
    auto &mw = writer->getWriterForMap( id_map );
    mw.getLayer( "elevation" ).block( 1, 0, 2, 2 ) << 77.77f, 88.88f, 99.99f, 11.11f;
    writer.reset();

    ASSERT_TRUE( waitFor(
        node,
        [&]() {
          float v = ( *sub_map->getMap( id_map )->elevationLayer() )( 1, 0 );
          return map_bag::IsKnownValue( v ) && std::abs( v - 77.77f ) < accuracy;
        },
        500ms ) );

    GridMapf expected( 4, 3 );
    // @formatter:off
    // clang-format off
    expected << 1.234f,  4.567f,  7.890f,
                77.77f,  88.88f,  5.678f,
                99.99f,  11.11f,  3.456f,
                6.789f,  9.012f,  NaN;
    // @formatter:on
    // clang-format on
    EXPECT_TRUE( EIGEN_MATRIX_NEAR( sub_map->getMap( id_map )->elevationLayer()->data(), expected,
                                    accuracy ) );
  }
}

TEST( MapBagCommunication, decodePredictiveRejectsOversizedMask )
{
  map_bag_msgs::msg::MapLayer msg;
  msg.rows = 1;
  msg.cols = 1;
  msg.compression_accuracy = 0.001f;
  msg.compression_method = map_bag_msgs::msg::MapLayer::COMPRESSION_PREDICTIVE_QUANTISATION;
  msg.data = { 0, 0, 0, 0, 2, 0, 0, 0, 1 }; // Offset 0, mask size 2, but only 1 byte follows
  EXPECT_THROW( message_conversions::decodeLayerData( msg ), std::runtime_error );
}

TEST( MapBagCommunication, publishSubscribeMultipleMaps )
{
  auto node = std::make_shared<rclcpp::Node>( "test_multi_map" );
  auto bag = std::make_shared<MapBag>( 0.05 );
  MapBagPublisher pub( *node, "test_multi", bag, { "elevation" }, {}, kUnthrottledUpdates );
  MapBagSubscriber sub( *node, "test_multi" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 200ms ) );
  MapBag::SharedPtr sub_map = sub.map();
  ASSERT_EQ( sub_map->size(), 0 );

  // Add 5 maps in a single writer scope - should arrive as one message
  constexpr int NUM_MAPS = 5;
  std::vector<map_bag::map_id_t> ids;
  {
    SCOPED_TRACE( "Add multiple maps" );
    auto writer = bag->lockForWrite();
    for ( int i = 0; i < NUM_MAPS; ++i ) {
      GridMapf data( 2, 2 );
      float v = static_cast<float>( i + 1 );
      // @formatter:off
      // clang-format off
      data << v, v * 2,
              v * 3, v * 4;
      // @formatter:on
      // clang-format on
      auto map_ptr = std::make_shared<Map>( data, Vector3d{ v, v, 0.0 }, 0.05 );
      writer->addMap( map_ptr );
      ids.push_back( map_ptr->id() );
    }
    writer.reset();

    ASSERT_TRUE( waitFor( node, [&sub_map]() { return sub_map->size() == NUM_MAPS; }, 500ms ) );
    for ( int i = 0; i < NUM_MAPS; ++i ) {
      ASSERT_NE( sub_map->getMap( ids[i] ), nullptr );
      float v = static_cast<float>( i + 1 );
      EXPECT_FLOAT_EQ( ( *sub_map->getMap( ids[i] )->elevationLayer() )( 0, 0 ), v );
    }
  }

  // Update multiple maps + create a new one in a single writer scope
  {
    SCOPED_TRACE( "Mixed update and create" );
    auto writer = bag->lockForWrite();
    // Update first two maps
    for ( int i = 0; i < 2; ++i ) {
      auto &mw = writer->getWriterForMap( ids[i] );
      mw.getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 99.0f + static_cast<float>( i );
    }
    // Create a new map
    GridMapf new_data( 2, 2 );
    // @formatter:off
    // clang-format off
    new_data << 100.0f, 200.0f,
                300.0f, 400.0f;
    // @formatter:on
    // clang-format on
    auto new_map = std::make_shared<Map>( new_data, Vector3d{ 10.0, 10.0, 0.0 }, 0.05 );
    writer->addMap( new_map );
    writer.reset();

    ASSERT_TRUE( waitFor( node, [&sub_map]() { return sub_map->size() == NUM_MAPS + 1; }, 500ms ) );
    // Verify updates
    EXPECT_FLOAT_EQ( ( *sub_map->getMap( ids[0] )->elevationLayer() )( 0, 0 ), 99.0f );
    EXPECT_FLOAT_EQ( ( *sub_map->getMap( ids[1] )->elevationLayer() )( 0, 0 ), 100.0f );
    // Verify new map
    ASSERT_NE( sub_map->getMap( new_map->id() ), nullptr );
    EXPECT_FLOAT_EQ( ( *sub_map->getMap( new_map->id() )->elevationLayer() )( 0, 0 ), 100.0f );
  }
}

// A get_map_bag snapshot can contain a map whose create/delete event is still in flight, because
// the writer commits data before dispatching events. The subscriber then replays an event for a
// map that is already present (CREATE) or already absent (DELETE) in its snapshot. The latter used
// to throw std::out_of_range out of the subscription callback. The subscriber must tolerate both.
TEST( MapBagCommunication, subscriberToleratesReplayedDeleteForMissingMap )
{
  auto node = std::make_shared<rclcpp::Node>( "test_map_bag_replayed_delete" );
  auto bag = std::make_shared<MapBag>( 0.05 );
  MapBagPublisher pub( *node, "test_replay", bag, { "elevation" }, {}, kUnthrottledUpdates );
  MapBagSubscriber sub( *node, "test_replay" );
  ASSERT_TRUE(
      waitFor( node, [&sub]() { return sub.status() == MapBagSubscriber::Status::OK; }, 200ms ) );

  // Spy on the publisher's stream to learn its id and the highest index it has emitted, so we can
  // craft a message the subscriber accepts as the next consecutive update.
  std::array<uint64_t, 4> publisher_id{};
  int64_t max_index = 0;
  auto spy = node->create_subscription<map_bag_msgs::msg::MapBagUpdate>(
      "test_replay/update", rclcpp::QoS( 50 ).reliable(),
      [&]( const map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr &msg ) {
        publisher_id = msg->publisher_id;
        max_index = std::max( max_index, msg->update_index );
      } );

  map_bag::map_id_t id_map;
  {
    GridMapf m = GridMapf::Zero( 2, 2 );
    auto map_ptr = std::make_shared<Map>( m, Vector3d::Zero(), 0.05 );
    auto writer = bag->lockForWrite();
    writer->addMap( map_ptr );
    writer.reset();
    id_map = map_ptr->id();
  }
  MapBag::SharedPtr sub_map = sub.map();
  ASSERT_TRUE( waitFor( node, [&]() { return sub_map->hasMap( id_map ); }, 200ms ) );
  ASSERT_NE( max_index, 0 );

  // Replay a delete for a map that never existed, at the next consecutive index.
  auto raw_pub = node->create_publisher<map_bag_msgs::msg::MapBagUpdate>(
      "test_replay/update", rclcpp::QoS( 50 ).reliable() );
  map_bag_msgs::msg::MapBagUpdate crafted;
  crafted.publisher_id = publisher_id;
  crafted.update_index = max_index + 1;
  map_bag_msgs::msg::MapBagUpdateEntry entry;
  entry.type = map_bag_msgs::msg::MapBagUpdateEntry::MAP_DELETED;
  entry.map.id = "this-map-does-not-exist";
  crafted.entries.push_back( entry );
  raw_pub->publish( crafted );

  // Spinning delivers the crafted message; before the fix this threw out of the callback.
  EXPECT_NO_THROW( waitFor( node, []() { return false; }, 200ms ) );
  // The subscriber must not have reloaded or lost its map over a spurious delete.
  EXPECT_EQ( sub.status(), MapBagSubscriber::Status::OK );
  EXPECT_TRUE( sub_map->hasMap( id_map ) );
}

int main( int argc, char **argv )
{
  rclcpp::init( argc, argv );
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
