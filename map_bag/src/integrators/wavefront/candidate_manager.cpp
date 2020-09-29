//
// Created by stefan.
//

#include "map_bag/integrators/wavefront/candidate_manager.hpp"
#include "map_bag/integrators/wavefront/debug_logger.hpp"
#include "map_bag/integrators/wavefront/integration/sparse_lidar_integration.hpp"
#include "map_bag/integrators/wavefront/patch_operations.hpp"
#include <algorithm>
#include <hector_math/iterators/eigen_iterator.h>

namespace map_bag::integrators::wavefront
{

namespace
{

float computeCandidateScore( const CandidatePatch &candidate, const Eigen::Vector3d &sensor_pos,
                             float distance_decay, float time_decay,
                             float floor_preference_multiplier, float known_percentage_multiplier,
                             const map_bag::clock::time_point &now )
{
  const double d = ( candidate.origin - sensor_pos ).squaredNorm();
  const double age =
      std::chrono::duration_cast<std::chrono::seconds>( now - candidate.creation_time ).count();
  // Puppy protection: New candidates get a known percentage boost that decays with age and distance
  const double known_puppy = age > 5 ? 0 : 0.5 * std::exp( -0.5 * age - 0.08 * d );
  const double known = known_puppy + candidate.percentage_known;
  const double floor = std::clamp( candidate.ceiling_log_odds, -10.0f, 10.0f );
  const double score = -distance_decay * d - floor_preference_multiplier * floor - time_decay * age;
  return static_cast<float>( known_percentage_multiplier * known + score );
}

int mergeCandidates( CandidateManager::CandidateBucket &bucket,
                     const WavefrontIntegratorSettings &settings, const Sensor &sensor,
                     const map_bag::clock::time_point &now, double resolution )
{
  int erased = 0;
  assert( bucket.size() > 0 );
  for ( size_t i = bucket.size() - 1; i > 0; --i ) {
    auto &target = bucket[i - 1];
    auto &source = bucket[i];
    int valid_count = 0;
    hector_math::iterateDenseBase( target.min_data, [&]( Eigen::Index row, Eigen::Index col ) {
      auto &source_min = source.min_data( row, col );
      if ( map_bag::IsUnknownValue( source_min ) )
        return;
      ++valid_count;
      auto &target_cell = target.cells( row, col );
      auto limit = map_bag::IsUnknownValue( target_cell.ground.value ) ? target.min
                                                                       : target_cell.ground.value;
      if ( source_min - settings.freespace_merge_threshold > limit )
        return;
      auto &source_cell = source.cells( row, col );
      if ( source_cell.ground.value <
           target.min_data( row, col ) - settings.freespace_merge_threshold ) {
        std::swap( source_cell.ground, target_cell.ground );
        std::swap( source_min, target.min_data( row, col ) );
        return;
      }
      if ( map_bag::IsUnknownValue( target_cell.ground.value ) ||
           target_cell.ground.value < source_cell.ground.value ) {
        target_cell.ground = source_cell.ground;
      }
      target.min = std::min( target.min, source_min );
      target.min_data( row, col ) = std::min( source_min, target.min_data( row, col ) );
      source_cell.ground = {};
      source_min = map_bag::UnknownValue;
      --valid_count;
    } );
    if ( valid_count == 0 ) {
      bucket.erase( bucket.begin() + i );
      ++erased;
      continue;
    }
    updatePatchStatistics( now, bucket[i], settings, resolution );
    updatePatchPlane( bucket[i], resolution );
  }
  updatePatchStatistics( now, bucket[0], settings, resolution );
  updatePatchPlane( bucket[0], resolution );
  return erased;
}
} // namespace

CandidateManager::CandidateManager( WavefrontIntegratorSettings settings, double resolution,
                                    Eigen::Index patch_size_cells )
    : settings_( std::move( settings ) ), resolution_( resolution ),
      patch_size_cells_( patch_size_cells )
{
}

CandidateManager::iterator CandidateManager::begin()
{
  return { candidates_map_.begin(), candidates_map_.end() };
}

CandidateManager::const_iterator CandidateManager::begin() const
{
  return { candidates_map_.begin(), candidates_map_.end() };
}

CandidateManager::iterator CandidateManager::end()
{
  return { candidates_map_.end(), candidates_map_.end() };
}

CandidateManager::const_iterator CandidateManager::end() const
{
  return { candidates_map_.end(), candidates_map_.end() };
}

CandidateManager::const_iterator CandidateManager::cbegin() const { return begin(); }

CandidateManager::const_iterator CandidateManager::cend() const { return end(); }

void CandidateManager::integrateSparseLidarCloud( const Sensor &sensor,
                                                  const map_bag::clock::time_point &stamp,
                                                  const std::vector<Eigen::Vector3f> &points )
{
  using namespace sparse_lidar_integration;
  const Eigen::Vector3f sensor_pos = sensor.pose.translation().cast<float>();
  const auto now = stamp;

  std::vector<PatchKey> keys_to_remove;
  for ( auto &[key, candidates] : candidates_map_ ) {
    for ( size_t i = 0; i < candidates.size(); ) {
      const auto &candidate = candidates[i];
      if ( candidate.creation_time +
               std::chrono::seconds( settings_.candidate_ceiling_eviction_grace_seconds ) >
           now ) {
        ++i;
        continue;
      }
      if ( candidate.ceiling_log_odds > WavefrontPatch::INITIAL_CEILING_LOG_ODDS &&
           sensor.pose.translation().z() > candidate.origin.z() ) {
        if ( debug_logger_ )
          debug_logger_->logEvictedCandidate( candidates[i] );
        candidates.erase( candidates.begin() + i );
        --size_;
      } else {
        ++i;
      }
    }
    if ( candidates.empty() )
      keys_to_remove.push_back( key );
  }
  for ( const auto &key : keys_to_remove ) candidates_map_.erase( key );

  for ( const auto &point : points ) {
    MapIndex index =
        computePatchIndex( point.head<2>().cast<double>(), patch_size_cells_, resolution_ );
    PatchKey key = getPatchKey( index.row, index.col );
    auto &candidates = candidates_map_[key];

    Eigen::Index row, col;
    if ( !map_bag::math::coordinateToIndex(
             computePatchOrigin( index.row, index.col, patch_size_cells_, resolution_ ),
             patch_size_cells_, patch_size_cells_, point.head<2>().cast<double>(), row, col,
             resolution_ ) ) {
      assert( false && "Point outside candidate patch bounds" );
      continue;
    }

    // Try existing candidates at this index in order of plane-distance to the point so the
    // closest surface wins; first-match-wins biased absorption by creation order and let older
    // wide-range patches capture points that belonged to a closer candidate.
    bool collected = false;
    for ( auto &candidate : candidates ) {
      if ( collectInCandidatePatch( candidate, row, col, point, sensor, resolution_, settings_ ) ) {
        collected = true;
        break;
      }
    }
    if ( collected )
      continue;

    CandidatePatch patch( createCandidatePatch( index, point.z(), resolution_, settings_, now ) );
    collectInCandidatePatch( patch, row, col, point, sensor, resolution_, settings_ );
    patch.score = computeCandidateScore(
        patch, sensor.pose.translation(), settings_.eviction_distance_decay_rate,
        settings_.eviction_time_decay_rate, settings_.eviction_floor_preference_multiplier,
        settings_.eviction_known_percentage_multiplier, now );

    if ( candidates.full() ) {
      if ( debug_logger_ )
        debug_logger_->logEvictedCandidate( candidates.back() );
      candidates.pop_back();
      insertSorted( candidates, std::move( patch ) );
    } else if ( size_ < settings_.max_candidates || tryEvictFor( key, patch ) ) {
      insertSorted( candidates, std::move( patch ) );
      ++size_;
    } else {
      // If we could not evict for this one, we remove the new bucket again if we just created it.
      if ( candidates.empty() )
        candidates_map_.erase( key );
    }
  }

  // Fold the per-cell scan buffers into the resolved surfaces (single update per cell), then
  // refresh statistics.
  for ( auto &[key, candidates] : candidates_map_ ) {
    bool any_updated = false;
    for ( auto &c : candidates ) {
      if ( !c.updated_in_current_scan )
        continue;
      any_updated = true;
      integrateScanInCandidatePatch( c, sensor, resolution_, settings_ );
      updatePatchStatistics( now, c, settings_, resolution_ );
      updatePatchPlane( c, resolution_ );
      updateCeilingProbability( sensor, now, c, resolution_ );
    }
    if ( any_updated ) {
      // The statistics update recomputes min, so restore the order before merging neighbors.
      sortBucket( candidates );
      size_ -= mergeCandidates( candidates, settings_, sensor, now, resolution_ );
      sortBucket( candidates );
    }

    for ( auto &c : candidates ) {
      c.score = computeCandidateScore(
          c, sensor.pose.translation(), settings_.eviction_distance_decay_rate,
          settings_.eviction_time_decay_rate, settings_.eviction_floor_preference_multiplier,
          settings_.eviction_known_percentage_multiplier, now );
    }
  }
}

void CandidateManager::insertSorted( CandidateBucket &bucket, CandidatePatch &&patch )
{
  bucket.emplace_back( std::move( patch ) );
  for ( size_t i = bucket.size() - 1; i > 0 && bucket[i - 1].min > bucket[i].min; --i )
    std::swap( bucket[i - 1], bucket[i] );
}

bool CandidateManager::addCandidate( CandidatePatch patch )
{
  auto &bucket = candidates_map_[getPatchKey( patch.index.row, patch.index.col )];
  if ( bucket.full() )
    return false;
  insertSorted( bucket, std::move( patch ) );
  ++size_;
  return true;
}

std::optional<std::reference_wrapper<CandidateManager::CandidateBucket>>
CandidateManager::getBucket( const PatchKey &key )
{
  auto it = candidates_map_.find( key );
  if ( it == candidates_map_.end() )
    return std::nullopt;
  return std::make_optional<std::reference_wrapper<CandidateBucket>>( it->second );
}

std::optional<std::reference_wrapper<const CandidateManager::CandidateBucket>>
CandidateManager::getBucket( const PatchKey &key ) const
{
  return const_cast<CandidateManager *>( this )->getBucket( key );
}

void CandidateManager::sortBucket( CandidateBucket &bucket )
{
  std::sort( bucket.begin(), bucket.end(),
             []( const CandidatePatch &a, const CandidatePatch &b ) { return a.min < b.min; } );
}

bool CandidateManager::tryEvictFor( const PatchKey &key, const CandidatePatch &patch )
{
  PatchKey key_to_evict = key;
  size_t smallest_index = 0;
  float min_score = std::numeric_limits<float>::max();

  for ( auto it = candidates_map_.begin(); it != candidates_map_.end(); ++it ) {
    auto &candidates = it->second;
    for ( size_t i = 0; i < candidates.size(); ++i ) {
      if ( candidates[i].score < min_score ) {
        min_score = candidates[i].score;
        key_to_evict = it->first;
        smallest_index = i;
      }
    }
  }
  if ( patch.score > min_score ) {
    auto it = candidates_map_.find( key_to_evict );
    auto &candidates = it->second;
    if ( debug_logger_ )
      debug_logger_->logEvictedCandidate( candidates[smallest_index] );
    candidates.erase( candidates.begin() + smallest_index );
    --size_;
    if ( candidates.empty() && key_to_evict != key )
      candidates_map_.erase( it );
    return true;
  }
  return false;
}

void CandidateManager::removeConsumed()
{
  std::vector<PatchKey> keys_to_remove;
  for ( auto &[key, candidates] : candidates_map_ ) {
    auto remove_it = std::remove_if( candidates.begin(), candidates.end(),
                                     []( const auto &p ) { return p.consumed; } );
    size_ -= std::distance( remove_it, candidates.end() );
    candidates.erase( remove_it, candidates.end() );
    if ( candidates.empty() )
      keys_to_remove.push_back( key );
  }
  for ( const auto &key : keys_to_remove ) candidates_map_.erase( key );
}

} // namespace map_bag::integrators::wavefront
