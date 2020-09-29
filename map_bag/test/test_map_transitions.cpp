//
// Created by Stefan Fabian on 24.02.26.
//

#include "map_bag/edit/map_bag_writer.hpp"
#include "map_bag/map_bag.hpp"

#include <gtest/gtest.h>

using namespace hector_math;
using namespace map_bag;

class MapTransitionsTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    map_bag_ = std::make_shared<MapBag>( 0.05, "map" );
    map_a_ = std::make_shared<Map>( 10, 10, Vector3d::Zero(), 0.05 );
    map_b_ = std::make_shared<Map>( 8, 8, Vector3d( 1.0, 0.0, 0.0 ), 0.05 );
    map_c_ = std::make_shared<Map>( 6, 6, Vector3d( 0.0, 1.0, 0.0 ), 0.05 );
    auto writer = map_bag_->lockForWrite();
    writer->addMap( map_a_ );
    writer->addMap( map_b_ );
    writer->addMap( map_c_ );
  }

  MapBag::SharedPtr map_bag_;
  Map::SharedPtr map_a_;
  Map::SharedPtr map_b_;
  Map::SharedPtr map_c_;
};

TEST_F( MapTransitionsTest, initiallyEmpty )
{
  EXPECT_TRUE( map_a_->transitions().empty() );
  EXPECT_FALSE( map_a_->hasTransitions() );
  EXPECT_FALSE( map_a_->hasTransitionTo( map_b_->id() ) );
}

TEST_F( MapTransitionsTest, addTransition )
{
  MapTransition t;
  t.target_map_id = map_b_->id();
  t.source_block = { 5, 0, 5, 10 };
  t.target_block = { 0, 0, 5, 8 };

  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( t );
  }

  EXPECT_TRUE( map_a_->hasTransitions() );
  EXPECT_TRUE( map_a_->hasTransitionTo( map_b_->id() ) );
  EXPECT_FALSE( map_a_->hasTransitionTo( map_c_->id() ) );
  ASSERT_EQ( map_a_->transitions().size(), 1u );
  EXPECT_EQ( map_a_->transitions()[0], t );
}

TEST_F( MapTransitionsTest, addTransitionByMove )
{
  MapTransition t;
  t.target_map_id = map_b_->id();
  t.source_block = { 0, 0, 3, 3 };
  t.target_block = { 5, 5, 3, 3 };

  MapTransition expected = t;

  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( std::move( t ) );
  }

  ASSERT_EQ( map_a_->transitions().size(), 1u );
  EXPECT_EQ( map_a_->transitions()[0], expected );
}

TEST_F( MapTransitionsTest, multipleTransitionsToSameTarget )
{
  MapTransition t1{ map_b_->id(), { 0, 0, 3, 3 }, { 0, 0, 3, 3 } };
  MapTransition t2{ map_b_->id(), { 7, 7, 3, 3 }, { 5, 5, 3, 3 } };

  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( t1 );
    map_writer.addTransition( t2 );
  }

  ASSERT_EQ( map_a_->transitions().size(), 2u );
  auto to_b = map_a_->transitionsTo( map_b_->id() );
  EXPECT_EQ( to_b.size(), 2u );
}

TEST_F( MapTransitionsTest, transitionsToDifferentTargets )
{
  MapTransition to_b{ map_b_->id(), { 0, 0, 5, 5 }, { 0, 0, 5, 5 } };
  MapTransition to_c{ map_c_->id(), { 5, 5, 5, 5 }, { 0, 0, 5, 5 } };

  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( to_b );
    map_writer.addTransition( to_c );
  }

  ASSERT_EQ( map_a_->transitions().size(), 2u );
  EXPECT_TRUE( map_a_->hasTransitionTo( map_b_->id() ) );
  EXPECT_TRUE( map_a_->hasTransitionTo( map_c_->id() ) );

  auto filtered_b = map_a_->transitionsTo( map_b_->id() );
  ASSERT_EQ( filtered_b.size(), 1u );
  EXPECT_EQ( filtered_b[0], to_b );

  auto filtered_c = map_a_->transitionsTo( map_c_->id() );
  ASSERT_EQ( filtered_c.size(), 1u );
  EXPECT_EQ( filtered_c[0], to_c );
}

TEST_F( MapTransitionsTest, removeSpecificTransition )
{
  MapTransition t1{ map_b_->id(), { 0, 0, 3, 3 }, { 0, 0, 3, 3 } };
  MapTransition t2{ map_b_->id(), { 7, 7, 3, 3 }, { 5, 5, 3, 3 } };

  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( t1 );
    map_writer.addTransition( t2 );
    EXPECT_EQ( map_writer.removeTransition( t1 ), 1u );
  }

  ASSERT_EQ( map_a_->transitions().size(), 1u );
  EXPECT_EQ( map_a_->transitions()[0], t2 );
}

TEST_F( MapTransitionsTest, removeNonExistentTransition )
{
  MapTransition t1{ map_b_->id(), { 0, 0, 3, 3 }, { 0, 0, 3, 3 } };
  MapTransition t2{ map_c_->id(), { 0, 0, 3, 3 }, { 0, 0, 3, 3 } };

  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( t1 );
    EXPECT_EQ( map_writer.removeTransition( t2 ), 0u );
  }

  ASSERT_EQ( map_a_->transitions().size(), 1u );
}

TEST_F( MapTransitionsTest, removeTransitionsToTarget )
{
  MapTransition t1{ map_b_->id(), { 0, 0, 3, 3 }, { 0, 0, 3, 3 } };
  MapTransition t2{ map_b_->id(), { 7, 7, 3, 3 }, { 5, 5, 3, 3 } };
  MapTransition t3{ map_c_->id(), { 5, 5, 5, 5 }, { 0, 0, 5, 5 } };

  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( t1 );
    map_writer.addTransition( t2 );
    map_writer.addTransition( t3 );
    EXPECT_EQ( map_writer.removeTransitionsTo( map_b_->id() ), 2u );
  }

  ASSERT_EQ( map_a_->transitions().size(), 1u );
  EXPECT_EQ( map_a_->transitions()[0], t3 );
}

TEST_F( MapTransitionsTest, clearTransitions )
{
  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( { map_b_->id(), { 0, 0, 5, 5 }, { 0, 0, 5, 5 } } );
    map_writer.addTransition( { map_c_->id(), { 5, 5, 5, 5 }, { 0, 0, 5, 5 } } );
    map_writer.clearTransitions();
  }

  EXPECT_TRUE( map_a_->transitions().empty() );
  EXPECT_FALSE( map_a_->hasTransitions() );
}

TEST_F( MapTransitionsTest, sourceBlockAdjustedOnResizeGrowAtStart )
{
  // map_a_ is 10x10. Place a transition at rows [2,6), cols [3,7).
  MapTransition t{ map_b_->id(), { 2, 3, 4, 4 }, { 0, 0, 4, 4 } };

  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( t );
    // Force resize by writing at negative indices - map grows at the start.
    Eigen::Index row = -5, col = -5;
    map_writer.resizeToFit( row, col, 1, 1 );
    // row and col now reflect the offset applied (they become >= 0)
  }

  ASSERT_EQ( map_a_->transitions().size(), 1u );
  const auto &result = map_a_->transitions()[0];
  // Source block should have shifted by the same offset that the map grew at the start.
  // The map grew by at least 5 rows/cols at the start, so x0 and y0 should have increased.
  EXPECT_GT( result.source_block.x0, 2 );
  EXPECT_GT( result.source_block.y0, 3 );
  // Size should be unchanged
  EXPECT_EQ( result.source_block.rows, 4 );
  EXPECT_EQ( result.source_block.cols, 4 );
  // Target block should be unchanged (belongs to the other map)
  EXPECT_EQ( result.target_block, t.target_block );
}

TEST_F( MapTransitionsTest, sourceBlockUnchangedOnResizeGrowAtEnd )
{
  // map_a_ is 10x10. Place a transition at rows [2,6), cols [3,7).
  MapTransition t{ map_b_->id(), { 2, 3, 4, 4 }, { 0, 0, 4, 4 } };

  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( t );
    // Force resize by writing beyond the current end - no offset to existing indices.
    Eigen::Index row = 15, col = 15;
    map_writer.resizeToFit( row, col, 1, 1 );
  }

  ASSERT_EQ( map_a_->transitions().size(), 1u );
  const auto &result = map_a_->transitions()[0];
  // Growing at the end does not shift existing indices.
  EXPECT_EQ( result.source_block.x0, 2 );
  EXPECT_EQ( result.source_block.y0, 3 );
  EXPECT_EQ( result.source_block.rows, 4 );
  EXPECT_EQ( result.source_block.cols, 4 );
}

TEST_F( MapTransitionsTest, sourceBlockAdjustedOnResizeContain )
{
  // Use resizeToContain which internally calls resizeToFit.
  MapTransition t{ map_b_->id(), { 5, 5, 3, 3 }, { 0, 0, 3, 3 } };

  // map_a_ origin is (0,0), resolution 0.05, 10x10 cells.
  // map extent: -0.25 to +0.25 in both x and y.
  // A point at (-1, -1) is well outside, forcing growth at the start.
  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( t );
    map_writer.resizeToContain( Vector2d( -1.0, -1.0 ) );
  }

  ASSERT_EQ( map_a_->transitions().size(), 1u );
  const auto &result = map_a_->transitions()[0];
  EXPECT_GT( result.source_block.x0, 5 );
  EXPECT_GT( result.source_block.y0, 5 );
  EXPECT_EQ( result.source_block.rows, 3 );
  EXPECT_EQ( result.source_block.cols, 3 );
}

TEST_F( MapTransitionsTest, transitionEquality )
{
  MapTransition t1{ "map1", { 0, 0, 5, 5 }, { 0, 0, 5, 5 } };
  MapTransition t2{ "map1", { 0, 0, 5, 5 }, { 0, 0, 5, 5 } };
  MapTransition t3{ "map2", { 0, 0, 5, 5 }, { 0, 0, 5, 5 } };
  MapTransition t4{ "map1", { 1, 0, 5, 5 }, { 0, 0, 5, 5 } };

  EXPECT_EQ( t1, t2 );
  EXPECT_NE( t1, t3 );
  EXPECT_NE( t1, t4 );
}

TEST_F( MapTransitionsTest, transitionsReadableWithoutWriter )
{
  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map_a_ );
    map_writer.addTransition( { map_b_->id(), { 0, 0, 5, 5 }, { 0, 0, 5, 5 } } );
  }

  auto lock = map_bag_->lockForRead();
  EXPECT_EQ( map_a_->transitions().size(), 1u );
}

TEST_F( MapTransitionsTest, transitionsAccessibleViaWriterDuringEditing )
{
  auto writer = map_bag_->lockForWrite();
  auto &map_writer = writer->getWriterForMap( map_a_ );
  map_writer.addTransition( { map_b_->id(), { 0, 0, 5, 5 }, { 0, 0, 5, 5 } } );

  EXPECT_EQ( map_writer.transitions().size(), 1u );
  EXPECT_EQ( map_writer.transitions()[0].target_map_id, map_b_->id() );
}

TEST_F( MapTransitionsTest, backbufferIsolation )
{
  // Live transitions must not change while a writer is active.
  auto writer = map_bag_->lockForWrite();
  auto &map_writer = writer->getWriterForMap( map_a_ );
  map_writer.addTransition( { map_b_->id(), { 0, 0, 5, 5 }, { 0, 0, 5, 5 } } );

  // Writer sees the new transition in its backbuffer
  EXPECT_EQ( map_writer.transitions().size(), 1u );
  // Live data on the map is still empty (backbuffer not yet applied)
  EXPECT_TRUE( map_a_->transitions().empty() );
}

TEST_F( MapTransitionsTest, transitionsIndependentPerMap )
{
  {
    auto writer = map_bag_->lockForWrite();
    auto &writer_a = writer->getWriterForMap( map_a_ );
    auto &writer_b = writer->getWriterForMap( map_b_ );
    writer_a.addTransition( { map_b_->id(), { 0, 0, 5, 5 }, { 0, 0, 5, 5 } } );
    writer_b.addTransition( { map_a_->id(), { 0, 0, 5, 5 }, { 0, 0, 5, 5 } } );
  }

  EXPECT_EQ( map_a_->transitions().size(), 1u );
  EXPECT_EQ( map_b_->transitions().size(), 1u );
  EXPECT_TRUE( map_a_->hasTransitionTo( map_b_->id() ) );
  EXPECT_TRUE( map_b_->hasTransitionTo( map_a_->id() ) );
  EXPECT_FALSE( map_c_->hasTransitions() );
}
