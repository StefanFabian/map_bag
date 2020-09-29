//
// Created by Stefan Fabian on 20.06.19.
//
#include "eigen_tests.h"
#include "output.h"

#include "map_bag/edit/map_bag_writer.hpp"
#include "map_bag/events/map_bag_listener.hpp"
#include "map_bag/layers/writable_layer.hpp"
#include "map_bag/map_bag.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <map>
#include <thread>

using namespace hector_math;
using namespace map_bag;

TEST( MapBagTest, submapInBounds )
{
  hector_math::GridMap<float> map( 6, 6 );
  // @formatter:off
  // clang-format off
  map << 0, 1, 1, 0, 1, 0,
         1, 2, 3, 0, 0, 0,
         0, 1, 4, 1, 1, 0,
         0, 0, 3, 0, 2, 0,
         2, 2, 3, 0, 1, 0,
         2, 4, 2, 0, 1, 4;
  // @formatter:on
  // clang-format on
  hector_math::Vector2<Eigen::Index> size;
  size << map.rows(), map.cols();
  MapBag::SharedPtr whm = std::make_shared<MapBag>( 0.05, "map" );
  auto entry =
      std::make_shared<Map>( map, hector_math::Vector3d( 0.05, 0.05, 0 ), 0.05, "map", 0.0, 0.0 );
  // Since row and col is even, origin is at multiple of resolution
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( entry->origin(), hector_math::Vector3d( 0.05, 0.05, 0 ), 1E-5 ) );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( entry->size(), hector_math::Vector2d( 0.3, 0.3 ), 1E-5 ) );
  whm->lockForWrite()->addMap( entry );

  // The map goes from [-0.1, -0.1] to [0.2, 0.2]

  // This submap is from [-0.05, 0.0] to [0.15, 0.1]
  SubMap::ConstSharedPtr submap = whm->getSubMap( { 0.05, 0.05, 0 }, 4, 2 );
  ASSERT_TRUE( submap != nullptr );
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( map.block( 1, 2, 4, 2 ), submap->data() ) );

  // Different size
  submap = whm->getSubMap( { 0.05, 0.05, 0 }, 2, 4 );
  ASSERT_TRUE( submap != nullptr );
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( map.block( 2, 1, 2, 4 ), submap->data() ) );

  // Different positions
  submap = whm->getSubMap( { -0.02, 0.05, 0 }, 4, 2 );
  ASSERT_TRUE( submap != nullptr );
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( map.block( 0, 2, 4, 2 ), submap->data() ) );
  submap = whm->getSubMap( { 0.001, 0.051, 0 }, 4, 2 );
  ASSERT_TRUE( submap != nullptr );
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( map.block( 0, 2, 4, 2 ), submap->data() ) );
  submap = whm->getSubMap( { 0.051, 0.051, 0 }, 4, 2 );
  ASSERT_TRUE( submap != nullptr );
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( map.block( 1, 2, 4, 2 ), submap->data() ) );

  submap = whm->getSubMap( { 0.074, 0.124, 0 }, 2, 4 );
  ASSERT_TRUE( submap != nullptr );
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( map.block( 2, 2, 2, 4 ), submap->data() ) );
  submap = whm->getSubMap( { 0.026, 0.074, 0 }, 2, 4 );
  ASSERT_TRUE( submap != nullptr );
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( map.block( 2, 1, 2, 4 ), submap->data() ) );
  submap = whm->getSubMap( { 0.074, 0.076, 0 }, 2, 4 );
  ASSERT_TRUE( submap != nullptr );
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( map.block( 2, 2, 2, 4 ), submap->data() ) );
  submap = whm->getSubMap( { 0.0249, 0.1249, 0 }, 2, 4 );
  ASSERT_TRUE( submap != nullptr );
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( map.block( 1, 2, 2, 4 ), submap->data() ) );
}

TEST( MapBagTest, submapOutOfBounds )
{
  hector_math::GridMap<float> map( 6, 6 );
  // Map is from -0.125,-0.125 to 0.175,0.175
  // @formatter:off
  // clang-format off
  map << 0, 1, 1, 0, 1, 0,
         1, 2, 3, 0, 0, 0,
         0, 1, 4, 1, 1, 0,
         0, 0, 3, 0, 2, 0,
         2, 2, 3, 0, 1, 0,
         2, 4, 2, 0, 1, 4;
  // @formatter:on
  // clang-format on
  hector_math::Vector2<Eigen::Index> size;
  size << map.rows(), map.cols();
  MapBag::SharedPtr whm = std::make_shared<MapBag>( 0.05, "map" );
  auto entry =
      std::make_shared<Map>( map, hector_math::Vector3d( 0.026, 0.026, 0 ), 0.05, "map", 0, 0 );
  whm->lockForWrite()->addMap( entry );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( entry->origin(), hector_math::Vector3d( 0.05, 0.05, 0 ), 1E-5 ) );
  // The map goes from [-0.1, -0.1] to [0.2, 0.2]

  EXPECT_EQ( nullptr, whm->getSubMap( { 0.276, 0.1, 0 }, 4, 2 ) );
  EXPECT_EQ( nullptr, whm->getSubMap( { -0.2, 0.0, 0 }, 4, 2 ) );
  EXPECT_EQ( nullptr, whm->getSubMap( { 0.0, -0.126, 0 }, 4, 2 ) );
}

TEST( MapBagTest, submapPartiallyInBounds )
{
  const float NaN = UnknownValue;
  hector_math::GridMap<float> map( 6, 6 );
  // @formatter:off
  // clang-format off
  map << 0, 1, 1, 0, 1, 0,
         1, 2, 3, 0, 0, 0,
         0, 1, 4, 1, 1, 0,
         0, 0, 3, 0, 2, 0,
         2, 2, 3, 0, 1, 0,
         2, 4, 2, 0, 1, 4;
  // @formatter:on
  // clang-format on
  hector_math::Vector2<Eigen::Index> size;
  size << map.rows(), map.cols();
  MapBag::SharedPtr whm = std::make_shared<MapBag>( 0.05, "map" );
  auto entry =
      std::make_shared<Map>( map, hector_math::Vector3d( 0.025, 0.025, 0 ), 0.05, "map", 0, 0 );
  whm->lockForWrite()->addMap( entry );
  // The map goes from [-0.125, -0.125] to [0.175, 0.175]

  SubMap::ConstSharedPtr submap = whm->getSubMap( { 0.175, 0.025, 0 }, 4, 2 );
  ASSERT_NE( nullptr, submap );
  hector_math::GridMap<float> expected( 4, 2 );
  // @formatter:off
  // clang-format off
  expected << 3, 0,
              2, 0,
              NaN, NaN,
              NaN, NaN;
  // @formatter:on
  // clang-format on
  EXPECT_TRUE( EIGEN_MATRIX_EQUAL( expected, submap->data() ) ) << submap->data();
}

namespace
{
//! Test listener that records callback order for lifecycle verification.
class RecordingListener : public MapBagListener
{
public:
  explicit RecordingListener( MapBag::ConstSharedPtr map_bag )
      : MapBagListener( std::move( map_bag ) )
  {
  }

  std::vector<std::string> events;
  //! Mask of the most recent merge, captured verbatim from the notification.
  Grid2D<bool> last_merge_mask;
  MapIndex last_merge_placement;
  //! Placement of every merge, keyed by source id, captured verbatim from each notification.
  std::map<map_id_t, MapIndex> merge_placements;

protected:
  void onUpdateBegin() noexcept override { events.push_back( "update_begin" ); }

  void onUpdateFinished() noexcept override { events.push_back( "update_finished" ); }

  void onMapUpdated( const MapUpdateInformation &info ) noexcept override
  {
    events.push_back( "map_updated(" + info.map->id() + ")" );
  }

  void onMapCreated( const MapCreateInformation &info ) noexcept override
  {
    events.push_back( "map_created(" + info.map->id() + ")" );
  }

  void onMapDeleted( const MapDeleteInformation & ) noexcept override
  {
    events.push_back( "map_deleted" );
  }

  void onMapMerged( const MapMergeInformation &info ) noexcept override
  {
    events.push_back( "map_merged(" + info.target->id() + "<-" + info.source->id() + ",)" );
    last_merge_mask = info.take_from_source;
    last_merge_placement = info.placement;
    merge_placements[info.source->id()] = info.placement;
  }

  void onMapBagCleared() noexcept override { events.push_back( "map_bag_cleared" ); }
};
} // namespace

TEST( MapBagTest, updateLifecycle )
{
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  RecordingListener listener( map_bag );

  // Add a map to an empty bag
  {
    hector_math::GridMapf data( 2, 2 );
    data << 1, 2, 3, 4;
    auto map_ptr = std::make_shared<Map>( data, hector_math::Vector3d( 0, 0, 0 ), 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( map_ptr );
  }
  // Empty bag triggers cleared + created
  ASSERT_GE( listener.events.size(), 3 );
  EXPECT_EQ( listener.events.front(), "update_begin" );
  EXPECT_EQ( listener.events.back(), "update_finished" );

  // Update a map
  listener.events.clear();
  {
    auto writer = map_bag->lockForWrite();
    auto &mw = writer->getWriterForMap( map_bag->begin()->second );
    mw.getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 99.0f;
  }
  ASSERT_GE( listener.events.size(), 3 );
  EXPECT_EQ( listener.events.front(), "update_begin" );
  EXPECT_EQ( listener.events.back(), "update_finished" );
  // Should contain a map_updated event
  bool has_map_updated = std::any_of( listener.events.begin(), listener.events.end(),
                                      []( const auto &e ) { return e.find( "map_updated" ) == 0; } );
  EXPECT_TRUE( has_map_updated );

  // Multiple operations in one writer scope
  listener.events.clear();
  {
    hector_math::GridMapf data( 2, 2 );
    data << 5, 6, 7, 8;
    auto new_map = std::make_shared<Map>( data, hector_math::Vector3d( 1, 1, 0 ), 0.05 );
    auto writer = map_bag->lockForWrite();
    // Update existing + create new
    auto &mw = writer->getWriterForMap( map_bag->begin()->second );
    mw.getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 50.0f;
    writer->addMap( new_map );
  }
  ASSERT_GE( listener.events.size(), 3 );
  EXPECT_EQ( listener.events.front(), "update_begin" );
  EXPECT_EQ( listener.events.back(), "update_finished" );
  // Should have both map_updated and map_created between begin and finished
  has_map_updated = std::any_of( listener.events.begin(), listener.events.end(),
                                 []( const auto &e ) { return e.find( "map_updated" ) == 0; } );
  bool has_map_created = std::any_of( listener.events.begin(), listener.events.end(),
                                      []( const auto &e ) { return e.find( "map_created" ) == 0; } );
  EXPECT_TRUE( has_map_updated );
  EXPECT_TRUE( has_map_created );
}

TEST( MapBagTest, layerCallbackCanReLockDuringWriterCommit )
{
  // Regression: a layer-level update callback must be able to acquire a read lock on the bag.
  // Previously the callback fired while the writer still held data_mutex_ exclusively, so a
  // subscriber calling lockForRead() self-deadlocked the writer commit.
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  {
    hector_math::GridMapf data( 2, 2 );
    data << 1, 2, 3, 4;
    auto map_ptr = std::make_shared<Map>( data, hector_math::Vector3d::Zero(), 0.05 );
    map_bag->lockForWrite()->addMap( map_ptr );
  }
  auto map = map_bag->begin()->second;

  std::atomic<bool> callback_ran{ false };
  auto subscription =
      map->getLayerBase( "elevation" )->registerUpdateCallback( [map_bag, &callback_ran]( const auto & ) {
        auto read_lock = map_bag->lockForRead(); // must not deadlock
        callback_ran = true;
      } );

  // Run the commit on a detached thread so a regression fails the assertion instead of hanging the
  // suite. The captured shared_ptrs keep the bag alive even if the thread stays stuck.
  auto done = std::make_shared<std::promise<void>>();
  auto done_future = done->get_future();
  std::thread( [map_bag, map, done] {
    {
      auto writer = map_bag->lockForWrite();
      writer->getWriterForMap( map ).getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 42.0f;
    }
    done->set_value();
  } ).detach();

  ASSERT_EQ( done_future.wait_for( std::chrono::seconds( 5 ) ), std::future_status::ready )
      << "Layer callback re-locking the bag deadlocked the writer commit.";
  EXPECT_TRUE( callback_ran );
}

TEST( MapBagTest, mergeMapPreservesExtraLayerData )
{
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  // An extra writable layer the merge must carry over, standing in for layers a dependent maintains
  // locally that are never derived from elevation.
  map_bag->addLayer( std::make_shared<WritableMapBagLayer>( "extra", UnknownValue ) );

  map_id_t id_a;
  map_id_t id_b;
  {
    GridMapf a_elev( 2, 2 );
    a_elev << 1, 2, 3, 4;
    auto a = std::make_shared<Map>( a_elev, hector_math::Vector3d::Zero(), 0.05 );
    GridMapf b_elev( 2, 2 );
    b_elev << 10, 20, 30, 40;
    // b sits two columns (2 * resolution in y) to the +y side of a, so it lands in a's grown columns.
    auto b = std::make_shared<Map>( b_elev, hector_math::Vector3d( 0, 0.1, 0 ), 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( a );
    writer->addMap( b );
    id_a = a->id();
    id_b = b->id();
  }
  {
    auto writer = map_bag->lockForWrite();
    writer->getWriterForMap( id_b ).getLayer( "extra" ).block( 0, 0, 2, 2 ) << 100, 200, 300, 400;
  }

  RecordingListener listener( map_bag );

  // Merge b into a: mergeMap grows a from 2x2 to 2x4 itself and folds b's layers into the grown
  // columns (placement derived from the origins), then records the merge.
  {
    auto writer = map_bag->lockForWrite();
    writer->mergeMap( map_bag->getMap( id_a ), map_bag->getMap( id_b ) );
  }

  EXPECT_FALSE( map_bag->hasMap( id_b ) );
  ASSERT_TRUE( map_bag->hasMap( id_a ) );

  // The source removal is announced as a merge, not a plain deletion.
  bool has_merge = std::any_of( listener.events.begin(), listener.events.end(),
                                []( const auto &e ) { return e.find( "map_merged" ) == 0; } );
  bool has_delete = std::any_of( listener.events.begin(), listener.events.end(),
                                 []( const auto &e ) { return e == "map_deleted"; } );
  EXPECT_TRUE( has_merge );
  EXPECT_FALSE( has_delete );

  // a now carries b's extra-layer values in the merged region.
  auto extra = map_bag->getMap( id_a )->getLayerAs<MapLayer>( "extra" )->data();
  ASSERT_EQ( extra.rows(), 2 );
  ASSERT_EQ( extra.cols(), 4 );
  GridMapf expected_extra( 2, 2 );
  expected_extra << 100, 200, 300, 400;
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( extra.block( 0, 2, 2, 2 ), expected_extra, 1E-6 ) );
}

TEST( MapBagTest, mergeMapOrdersChainedMerges )
{
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  map_id_t id0;
  map_id_t id1;
  map_id_t id2;
  {
    auto make = [&]( const hector_math::Vector3d &origin ) {
      GridMapf e( 2, 2 );
      e << 1, 1, 1, 1;
      return std::make_shared<Map>( e, origin, 0.05 );
    };
    // All three share the same footprint: each merge folds a fully-overlapping source at offset (0,0),
    // so the chain needs no resize and exercises only the ordering of the merge notifications.
    auto m0 = make( hector_math::Vector3d::Zero() );
    auto m1 = make( hector_math::Vector3d::Zero() );
    auto m2 = make( hector_math::Vector3d::Zero() );
    auto writer = map_bag->lockForWrite();
    writer->addMap( m0 );
    writer->addMap( m1 );
    writer->addMap( m2 );
    id0 = m0->id();
    id1 = m1->id();
    id2 = m2->id();
  }

  RecordingListener listener( map_bag );

  // m1 absorbs m2, then m0 absorbs m1: m1 is a target then a source. The merge that produces m1
  // must be emitted before the one that consumes it so dependents replay the chain correctly.
  {
    auto writer = map_bag->lockForWrite();
    writer->mergeMap( map_bag->getMap( id1 ), map_bag->getMap( id2 ) );
    writer->mergeMap( map_bag->getMap( id0 ), map_bag->getMap( id1 ) );
  }

  EXPECT_TRUE( map_bag->hasMap( id0 ) );
  EXPECT_FALSE( map_bag->hasMap( id1 ) );
  EXPECT_FALSE( map_bag->hasMap( id2 ) );

  std::vector<std::string> merges;
  for ( const auto &e : listener.events )
    if ( e.find( "map_merged" ) == 0 )
      merges.push_back( e );
  ASSERT_EQ( merges.size(), 2u );
  EXPECT_EQ( merges[0], "map_merged(" + id1 + "<-" + id2 + ",)" );
  EXPECT_EQ( merges[1], "map_merged(" + id0 + "<-" + id1 + ",)" );
  bool has_delete = std::any_of( listener.events.begin(), listener.events.end(),
                                 []( const auto &e ) { return e == "map_deleted"; } );
  EXPECT_FALSE( has_delete );
}

TEST( MapBagTest, chainedMergeShiftsEarlierPlacementOnLowSideResize )
{
  // Regression: two sources fold into the same target in one scope. The first merge grows the
  // target on the +y (high) side and records its placement. The second merge grows the target on
  // the -x (low) side, which shifts the target's whole index space by the low-side growth. The
  // first merge's recorded placement is in the pre-shift frame and must be advanced by the same
  // delta, or the merge announced to dependents lands the source at the wrong cell.
  auto map_bag = std::make_shared<MapBag>( 0.05 );

  map_id_t id_t;
  map_id_t id_a;
  map_id_t id_b;
  {
    GridMapf t_elev( 2, 2 );
    t_elev << 1, 2, 3, 4;
    auto t = std::make_shared<Map>( t_elev, hector_math::Vector3d::Zero(), 0.05 );
    // a sits two columns to the +y side: folds into the target's grown high-side columns, no index shift.
    GridMapf a_elev( 2, 2 );
    a_elev << 10, 20, 30, 40;
    auto a = std::make_shared<Map>( a_elev, hector_math::Vector3d( 0, 0.1, 0 ), 0.05 );
    // b sits two rows to the -x side: folds into grown low-side rows, shifting every existing cell +2 rows.
    GridMapf b_elev( 2, 2 );
    b_elev << 50, 60, 70, 80;
    auto b = std::make_shared<Map>( b_elev, hector_math::Vector3d( -0.1, 0, 0 ), 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( t );
    writer->addMap( a );
    writer->addMap( b );
    id_t = t->id();
    id_a = a->id();
    id_b = b->id();
  }

  RecordingListener listener( map_bag );

  {
    auto writer = map_bag->lockForWrite();
    writer->mergeMap( map_bag->getMap( id_t ), map_bag->getMap( id_a ) );
    writer->mergeMap( map_bag->getMap( id_t ), map_bag->getMap( id_b ) );
  }

  ASSERT_TRUE( map_bag->hasMap( id_t ) );
  EXPECT_FALSE( map_bag->hasMap( id_a ) );
  EXPECT_FALSE( map_bag->hasMap( id_b ) );

  // Final target is 4x4: a in the high-side columns shifted down by b's low-side growth, b in the low rows.
  auto elevation = map_bag->getMap( id_t )->getLayerAs<MapLayer>( "elevation" )->data();
  ASSERT_EQ( elevation.rows(), 4 );
  ASSERT_EQ( elevation.cols(), 4 );

  // b's low-side resize shifted a from rows 0-1 to rows 2-3; its announced placement must follow.
  ASSERT_TRUE( listener.merge_placements.count( id_a ) );
  ASSERT_TRUE( listener.merge_placements.count( id_b ) );
  EXPECT_EQ( listener.merge_placements[id_a].row, 2 );
  EXPECT_EQ( listener.merge_placements[id_a].col, 2 );
  EXPECT_EQ( listener.merge_placements[id_b].row, 0 );
  EXPECT_EQ( listener.merge_placements[id_b].col, 0 );

  // The announced placement must point at the source's actual folded data in the final target.
  GridMapf expected_a( 2, 2 );
  expected_a << 10, 20, 30, 40;
  const MapIndex &pa = listener.merge_placements[id_a];
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( elevation.block( pa.row, pa.col, 2, 2 ), expected_a, 1E-6 ) );
  GridMapf expected_b( 2, 2 );
  expected_b << 50, 60, 70, 80;
  const MapIndex &pb = listener.merge_placements[id_b];
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( elevation.block( pb.row, pb.col, 2, 2 ), expected_b, 1E-6 ) );
}

TEST( MapBagTest, lowSideResizeShiftsPlacementRecordedByReplayOverload )
{
  // Regression: a placement recorded via the public replay overload (externally supplied placement/mask)
  // must also be advanced when a later originating merge into the same target performs a low-side resize.
  // The replay overload never resizes, so it cannot create staleness itself; the guarantee is that the
  // originating overload's correction loops over every recorded merge for the target, replay-recorded ones
  // included. This holds regardless of caller discipline, so the public interface is safe on its own.
  auto map_bag = std::make_shared<MapBag>( 0.05 );

  map_id_t id_t;
  map_id_t id_a;
  map_id_t id_b;
  {
    GridMapf t_elev( 2, 2 );
    t_elev << 1, 1, 1, 1;
    auto t = std::make_shared<Map>( t_elev, hector_math::Vector3d::Zero(), 0.05 );
    GridMapf a_elev( 2, 2 );
    a_elev << 10, 20, 30, 40;
    auto a = std::make_shared<Map>( a_elev, hector_math::Vector3d::Zero(), 0.05 );
    // b sits two rows to the -x side: an originating merge folds it into grown low-side rows,
    // shifting every existing cell (a's already-folded data included) +2 rows.
    GridMapf b_elev( 2, 2 );
    b_elev << 50, 60, 70, 80;
    auto b = std::make_shared<Map>( b_elev, hector_math::Vector3d( -0.1, 0, 0 ), 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( t );
    writer->addMap( a );
    writer->addMap( b );
    id_t = t->id();
    id_a = a->id();
    id_b = b->id();
  }

  RecordingListener listener( map_bag );

  {
    auto writer = map_bag->lockForWrite();
    // Replay overload with an externally supplied placement: fold a fully over t at (0,0).
    Grid2D<bool> take_all( 2, 2 );
    for ( const auto &[row, col] : Grid2DIndexIterator( take_all ) ) take_all( row, col ) = true;
    writer->mergeMap( id_t, id_a, MapIndex{ 0, 0 }, take_all );
    // Originating merge that grows t on the -x (low) side, shifting a's recorded placement +2 rows.
    writer->mergeMap( map_bag->getMap( id_t ), map_bag->getMap( id_b ) );
  }

  ASSERT_TRUE( map_bag->hasMap( id_t ) );
  EXPECT_FALSE( map_bag->hasMap( id_a ) );
  EXPECT_FALSE( map_bag->hasMap( id_b ) );

  auto elevation = map_bag->getMap( id_t )->getLayerAs<MapLayer>( "elevation" )->data();
  ASSERT_EQ( elevation.rows(), 4 );
  ASSERT_EQ( elevation.cols(), 2 );

  // The replay-recorded placement (0,0) must have followed the low-side shift to (2,0).
  ASSERT_TRUE( listener.merge_placements.count( id_a ) );
  ASSERT_TRUE( listener.merge_placements.count( id_b ) );
  EXPECT_EQ( listener.merge_placements[id_a].row, 2 );
  EXPECT_EQ( listener.merge_placements[id_a].col, 0 );
  EXPECT_EQ( listener.merge_placements[id_b].row, 0 );
  EXPECT_EQ( listener.merge_placements[id_b].col, 0 );

  // Each announced placement must point at the source's actual folded data in the final target.
  GridMapf expected_a( 2, 2 );
  expected_a << 10, 20, 30, 40;
  const MapIndex &pa = listener.merge_placements[id_a];
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( elevation.block( pa.row, pa.col, 2, 2 ), expected_a, 1E-6 ) );
  GridMapf expected_b( 2, 2 );
  expected_b << 50, 60, 70, 80;
  const MapIndex &pb = listener.merge_placements[id_b];
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( elevation.block( pb.row, pb.col, 2, 2 ), expected_b, 1E-6 ) );
}

TEST( MapBagTest, replayMergeGrowsTargetWhenPlacementNeedsResize )
{
  // The replay overload takes an arbitrary external placement. One that does not fit the current
  // target (here the source lands in columns the 2x2 target does not have yet) must grow the target
  // to fit rather than write out of bounds, and fold the source at the resized placement.
  auto map_bag = std::make_shared<MapBag>( 0.05 );

  map_id_t id_t;
  map_id_t id_a;
  {
    GridMapf t_elev( 2, 2 );
    t_elev << 1, 2, 3, 4;
    auto t = std::make_shared<Map>( t_elev, hector_math::Vector3d::Zero(), 0.05 );
    GridMapf a_elev( 2, 2 );
    a_elev << 10, 20, 30, 40;
    auto a = std::make_shared<Map>( a_elev, hector_math::Vector3d::Zero(), 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( t );
    writer->addMap( a );
    id_t = t->id();
    id_a = a->id();
  }

  RecordingListener listener( map_bag );

  {
    auto writer = map_bag->lockForWrite();
    // Placement (0,2) puts the 2x2 source in columns 2-3, which the 2x2 target does not have. The
    // replay overload must grow the target instead of folding out of bounds.
    Grid2D<bool> take_all( 2, 2 );
    for ( const auto &[row, col] : Grid2DIndexIterator( take_all ) ) take_all( row, col ) = true;
    writer->mergeMap( id_t, id_a, MapIndex{ 0, 2 }, take_all );
  }

  ASSERT_TRUE( map_bag->hasMap( id_t ) );
  EXPECT_FALSE( map_bag->hasMap( id_a ) );

  auto elevation = map_bag->getMap( id_t )->getLayerAs<MapLayer>( "elevation" )->data();
  ASSERT_EQ( elevation.rows(), 2 );
  ASSERT_EQ( elevation.cols(), 4 );

  // No low-side growth, so the placement is unchanged and the source folds at (0,2).
  ASSERT_TRUE( listener.merge_placements.count( id_a ) );
  EXPECT_EQ( listener.merge_placements[id_a].row, 0 );
  EXPECT_EQ( listener.merge_placements[id_a].col, 2 );
  GridMapf expected_a( 2, 2 );
  expected_a << 10, 20, 30, 40;
  const MapIndex &pa = listener.merge_placements[id_a];
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( elevation.block( pa.row, pa.col, 2, 2 ), expected_a, 1E-6 ) );
}

TEST( MapBagTest, replayMergeLowSideResizeShiftsEarlierMerge )
{
  // A replay placement needing low-side growth grows the target AND shifts every merge already recorded
  // against it, exactly like an originating merge. Here a second replay merge at (-2,0) grows the target
  // two rows on the low side, shifting the first replay merge's recorded placement from (0,0) to (2,0).
  auto map_bag = std::make_shared<MapBag>( 0.05 );

  map_id_t id_t;
  map_id_t id_a;
  map_id_t id_b;
  {
    auto make = [&]( float base ) {
      GridMapf e( 2, 2 );
      e << base, base + 1, base + 2, base + 3;
      return std::make_shared<Map>( e, hector_math::Vector3d::Zero(), 0.05 );
    };
    auto t = make( 1 );
    auto a = make( 10 );
    auto b = make( 50 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( t );
    writer->addMap( a );
    writer->addMap( b );
    id_t = t->id();
    id_a = a->id();
    id_b = b->id();
  }

  RecordingListener listener( map_bag );

  {
    auto writer = map_bag->lockForWrite();
    Grid2D<bool> take_all( 2, 2 );
    for ( const auto &[row, col] : Grid2DIndexIterator( take_all ) ) take_all( row, col ) = true;
    // a folds over the target at (0,0) - fits, no resize.
    writer->mergeMap( id_t, id_a, MapIndex{ 0, 0 }, take_all );
    // b at (-2,0) needs two low-side rows: grows the target to 4x2 and shifts a's recorded placement +2.
    writer->mergeMap( id_t, id_b, MapIndex{ -2, 0 }, take_all );
  }

  ASSERT_TRUE( map_bag->hasMap( id_t ) );
  EXPECT_FALSE( map_bag->hasMap( id_a ) );
  EXPECT_FALSE( map_bag->hasMap( id_b ) );

  auto elevation = map_bag->getMap( id_t )->getLayerAs<MapLayer>( "elevation" )->data();
  ASSERT_EQ( elevation.rows(), 4 );
  ASSERT_EQ( elevation.cols(), 2 );

  ASSERT_TRUE( listener.merge_placements.count( id_a ) );
  ASSERT_TRUE( listener.merge_placements.count( id_b ) );
  EXPECT_EQ( listener.merge_placements[id_a].row, 2 );
  EXPECT_EQ( listener.merge_placements[id_a].col, 0 );
  EXPECT_EQ( listener.merge_placements[id_b].row, 0 );
  EXPECT_EQ( listener.merge_placements[id_b].col, 0 );

  GridMapf expected_a( 2, 2 );
  expected_a << 10, 11, 12, 13;
  const MapIndex &pa = listener.merge_placements[id_a];
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( elevation.block( pa.row, pa.col, 2, 2 ), expected_a, 1E-6 ) );
  GridMapf expected_b( 2, 2 );
  expected_b << 50, 51, 52, 53;
  const MapIndex &pb = listener.merge_placements[id_b];
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( elevation.block( pb.row, pb.col, 2, 2 ), expected_b, 1E-6 ) );
}

TEST( MapBagTest, mergeSourceIntoTwoTargetsThrows )
{
  // A merge queues its source for removal, and getWriterForMap rejects a removal-queued map. So
  // merging one source into a second target throws: the 1:1 source->target merge cannot fan a
  // single source into several targets, and the merge protocol (the source is removed by its single
  // merge notification) could not be replayed by dependents if it did.
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  map_id_t id_s;
  map_id_t id_a;
  map_id_t id_b;
  {
    auto make = []() {
      GridMapf e( 2, 2 );
      e << 1, 1, 1, 1;
      return std::make_shared<Map>( e, hector_math::Vector3d::Zero(), 0.05 );
    };
    auto s = make();
    auto a = make();
    auto b = make();
    auto writer = map_bag->lockForWrite();
    writer->addMap( s );
    writer->addMap( a );
    writer->addMap( b );
    id_s = s->id();
    id_a = a->id();
    id_b = b->id();
  }

  auto writer = map_bag->lockForWrite();
  writer->mergeMap( map_bag->getMap( id_a ), map_bag->getMap( id_s ) );
  // s is now queued for removal; folding it into a second target must throw rather than corrupt the
  // merge protocol.
  EXPECT_THROW( writer->mergeMap( map_bag->getMap( id_b ), map_bag->getMap( id_s ) ),
                std::invalid_argument );
}

TEST( MapBagTest, chainedMergeFoldsSourceDataThroughToFinalTarget )
{
  // Chained merge A->B then B->C, where B is a target then a source and every step resizes. B's
  // fold of A lives only in B's (uncommitted) writer when B is folded into C, so the fold-through
  // must see it; B is frozen as a merge target yet must stay readable as the next merge's source.
  // Confirms A's data reaches C and the two merges are announced in dependency order.
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  map_id_t id_a;
  map_id_t id_b;
  map_id_t id_c;
  {
    // a carries known values; b and c start fully unknown so each fold is taken in full.
    GridMapf a_elev( 2, 2 );
    a_elev << 10, 20, 30, 40;
    // a sits two columns to the +y side of b, so folding a into b grows b's high-side columns.
    auto a = std::make_shared<Map>( a_elev, hector_math::Vector3d( 0, 0.1, 0 ), 0.05 );
    GridMapf unknown( 2, 2 );
    unknown << UnknownValue, UnknownValue, UnknownValue, UnknownValue;
    auto b = std::make_shared<Map>( unknown, hector_math::Vector3d::Zero(), 0.05 );
    auto c = std::make_shared<Map>( unknown, hector_math::Vector3d::Zero(), 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( a );
    writer->addMap( b );
    writer->addMap( c );
    id_a = a->id();
    id_b = b->id();
    id_c = c->id();
  }

  RecordingListener listener( map_bag );

  {
    auto writer = map_bag->lockForWrite();
    writer->mergeMap( map_bag->getMap( id_b ),
                      map_bag->getMap( id_a ) ); // b absorbs a (b grows to 2x4)
    writer->mergeMap( map_bag->getMap( id_c ),
                      map_bag->getMap( id_b ) ); // c absorbs b (c grows to 2x4)
  }

  // Only the final target survives.
  EXPECT_FALSE( map_bag->hasMap( id_a ) );
  EXPECT_FALSE( map_bag->hasMap( id_b ) );
  ASSERT_TRUE( map_bag->hasMap( id_c ) );

  // a's values flowed a->b->c: b held them in columns 2-3, and folding b into c carried them there.
  auto elevation = map_bag->getMap( id_c )->getLayerAs<MapLayer>( "elevation" )->data();
  ASSERT_EQ( elevation.rows(), 2 );
  ASSERT_EQ( elevation.cols(), 4 );
  GridMapf expected_a( 2, 2 );
  expected_a << 10, 20, 30, 40;
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( elevation.block( 0, 2, 2, 2 ), expected_a, 1E-6 ) );

  // Merges announced in dependency order: b<-a before c<-b.
  std::vector<std::string> merges;
  for ( const auto &e : listener.events )
    if ( e.find( "map_merged" ) == 0 )
      merges.push_back( e );
  ASSERT_EQ( merges.size(), 2u );
  EXPECT_EQ( merges[0], "map_merged(" + id_b + "<-" + id_a + ",)" );
  EXPECT_EQ( merges[1], "map_merged(" + id_c + "<-" + id_b + ",)" );
}

TEST( MapBagTest, mergeFreezesTargetAndCapturesMaskAtMergeTime )
{
  // The merge decision is captured when the merge happens and shipped verbatim. A re-derivation from the
  // target's elevation could diverge dependents' extra layers, so an originating merge freezes the merged
  // target's layer data: a later write throws, making such divergence impossible by construction.
  auto map_bag = std::make_shared<MapBag>( 0.05 );

  map_id_t id_a;
  map_id_t id_b;
  {
    GridMapf a_elev( 2, 2 );
    // a is entirely unknown, so every merged cell takes b's value.
    a_elev << UnknownValue, UnknownValue, UnknownValue, UnknownValue;
    auto a = std::make_shared<Map>( a_elev, hector_math::Vector3d::Zero(), 0.05 );
    GridMapf b_elev( 2, 2 );
    b_elev << 10, 20, 30, 40;
    auto b = std::make_shared<Map>( b_elev, hector_math::Vector3d::Zero(), 0.05 );
    auto writer = map_bag->lockForWrite();
    writer->addMap( a );
    writer->addMap( b );
    id_a = a->id();
    id_b = b->id();
  }

  RecordingListener listener( map_bag );

  {
    auto writer = map_bag->lockForWrite();
    writer->mergeMap( map_bag->getMap( id_a ), map_bag->getMap( id_b ) );
    // The merged target is now frozen: reads and metadata still work, only layer-data writes throw.
    EXPECT_TRUE( writer->getWriterForMap( id_a ).isReadOnly() );
    EXPECT_NO_THROW( (void)writer->getWriterForMap( id_a ).origin() );
    // Editing the target's elevation after the merge throws - the freeze prevents any post-merge
    // change that could diverge from the shipped mask.
    EXPECT_THROW( writer->getWriterForMap( id_a ).getLayer( "elevation" ).block( 0, 0, 2, 2 ),
                  std::logic_error );
  }

  // The shipped mask reflects the merge-time decision (take b everywhere a was unknown).
  ASSERT_EQ( listener.last_merge_mask.rows(), 2 );
  ASSERT_EQ( listener.last_merge_mask.cols(), 2 );
  for ( Eigen::Index row = 0; row < 2; ++row )
    for ( Eigen::Index col = 0; col < 2; ++col )
      EXPECT_TRUE( listener.last_merge_mask( row, col ) )
          << "mask must be frozen at merge time at (" << row << "," << col << ")";
}

TEST( MapBagTest, editingMergedSourceThrows )
{
  // Regression: a merge source is removed; editing it afterward must throw, not silently drop the
  // edit. Both the id and the shared-ptr accessor must reject it consistently.
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  map_id_t id_a;
  map_id_t id_b;
  {
    auto make = []() {
      GridMapf e( 2, 2 );
      e << 1, 1, 1, 1;
      return std::make_shared<Map>( e, hector_math::Vector3d::Zero(), 0.05 );
    };
    auto a = make();
    auto b = make();
    auto writer = map_bag->lockForWrite();
    writer->addMap( a );
    writer->addMap( b );
    id_a = a->id();
    id_b = b->id();
  }

  auto writer = map_bag->lockForWrite();
  auto b_ptr = map_bag->getMap( id_b );
  writer->mergeMap( map_bag->getMap( id_a ), b_ptr );
  EXPECT_THROW( (void)writer->getWriterForMap( id_b ), std::invalid_argument );
  EXPECT_THROW( (void)writer->getWriterForMap( b_ptr ), std::invalid_argument );
}

TEST( MapBagTest, mergeFreezesOnlyMergedMapsAndKeepsMetadataEditable )
{
  // A merge freezes only the merged maps' layer data, not the whole scope: an unrelated map stays
  // fully editable, while the merged target rejects data writes but still serves reads and metadata
  // edits (origin, transitions).
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  map_id_t id_a;
  map_id_t id_b;
  map_id_t id_c;
  {
    auto make = []() {
      GridMapf e( 2, 2 );
      e << 1, 1, 1, 1;
      return std::make_shared<Map>( e, hector_math::Vector3d::Zero(), 0.05 );
    };
    auto a = make();
    auto b = make();
    auto c = make();
    auto writer = map_bag->lockForWrite();
    writer->addMap( a );
    writer->addMap( b );
    writer->addMap( c );
    id_a = a->id();
    id_b = b->id();
    id_c = c->id();
  }

  auto writer = map_bag->lockForWrite();
  // Layer writer for the unrelated map c obtained BEFORE the merge.
  auto &c_layer = writer->getWriterForMap( id_c ).getLayer( "elevation" );
  EXPECT_NO_THROW( c_layer.block( 0, 0, 2, 2 ) );

  writer->mergeMap( map_bag->getMap( id_a ), map_bag->getMap( id_b ) );

  // The unrelated map c is untouched by the merge: still writable, not flagged read-only.
  EXPECT_FALSE( writer->getWriterForMap( id_c ).isReadOnly() );
  EXPECT_NO_THROW( c_layer.block( 0, 0, 2, 2 ) );

  // The merged target rejects layer-data writes...
  auto &a_writer = writer->getWriterForMap( id_a );
  EXPECT_TRUE( a_writer.isReadOnly() );
  EXPECT_THROW( a_writer.getLayer( "elevation" ).block( 0, 0, 2, 2 ), std::logic_error );
  // ...but reads and metadata (origin, transitions) stay editable.
  EXPECT_NO_THROW( (void)a_writer.getLayer( "elevation" ).rows() );
  EXPECT_NO_THROW( a_writer.setOrigin( hector_math::Vector3d::Zero() ) );
  EXPECT_NO_THROW( a_writer.clearTransitions() );
}

TEST( MapBagTest, writerCanResolveMapAddedInSameScopeById )
{
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  hector_math::GridMapf data( 2, 2 );
  data << 0.0f, 0.0f, 0.0f, 0.0f;
  auto map = std::make_shared<Map>( data, hector_math::Vector3d::Zero(), 0.05 );
  map_id_t id;

  {
    auto writer = map_bag->lockForWrite();
    writer->addMap( map );
    id = map->id();
    auto &map_writer = writer->getWriterForMap( id );
    map_writer.getLayer( "elevation" ).block( 0, 0, 1, 1 ) << 42.0f;
  }

  ASSERT_EQ( map_bag->size(), 1 );
  ASSERT_EQ( map_bag->getMap( id ), map );
  EXPECT_FLOAT_EQ( ( *map_bag->getMap( id )->elevationLayer() )( 0, 0 ), 42.0f );
}

TEST( MapBagTest, writerHasMapAccountsForPendingAddAndRemove )
{
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  hector_math::GridMapf data = hector_math::GridMapf::Zero( 2, 2 );
  auto committed = std::make_shared<Map>( data, hector_math::Vector3d::Zero(), 0.05 );
  map_bag->lockForWrite()->addMap( committed );
  const map_id_t committed_id = committed->id();

  auto writer = map_bag->lockForWrite();
  EXPECT_TRUE( writer->hasMap( committed_id ) );
  EXPECT_FALSE( writer->hasMap( "no-such-map" ) );

  // A map added in this scope is visible before commit.
  auto pending = std::make_shared<Map>( data, hector_math::Vector3d( 1, 1, 0 ), 0.05 );
  writer->addMap( pending );
  EXPECT_TRUE( writer->hasMap( pending->id() ) );

  // A map removed in this scope is no longer reported, even though it is still committed.
  writer->removeMap( committed_id );
  EXPECT_FALSE( writer->hasMap( committed_id ) );
}

int main( int argc, char **argv )
{
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
