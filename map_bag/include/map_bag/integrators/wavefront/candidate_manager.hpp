//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_CANDIDATE_MANAGER_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_CANDIDATE_MANAGER_HPP

#include "map_bag/integrators/sensor.hpp"
#include "map_bag/integrators/wavefront/candidate_patch.hpp"
#include "map_bag/integrators/wavefront/dynamic_patch_grid.hpp"
#include "map_bag/integrators/wavefront/patch_operations.hpp"
#include "map_bag/integrators/wavefront/wavefront_integrator_settings.hpp"
#include <algorithm>
#include <hector_math/containers/bounded_vector.h>
#include <iterator>
#include <optional>
#include <type_traits>
#include <unordered_map>

namespace map_bag::integrators::wavefront
{
class WavefrontDebugLogger;

class CandidateManager
{
  //! Flattens the per-key buckets into a single sequence of candidate patches.
  template<bool Const>
  class PatchIterator;

public:
  //! Candidates in a bucket are kept sorted by ascending min.
  using CandidateBucket = hector_math::BoundedVector<CandidatePatch, 8>;
  using CandidateMap = std::unordered_map<PatchKey, CandidateBucket>;

  using iterator = PatchIterator<false>;
  using const_iterator = PatchIterator<true>;

  CandidateManager( WavefrontIntegratorSettings settings, double resolution,
                    Eigen::Index patch_size_cells );

  iterator begin();
  iterator end();
  const_iterator begin() const;
  const_iterator end() const;
  const_iterator cbegin() const;
  const_iterator cend() const;

  size_t size() const { return size_; }

  void integrateSparseLidarCloud( const Sensor &sensor, const map_bag::clock::time_point &stamp,
                                  const std::vector<Eigen::Vector3f> &points );

  //! Adds an already prepared candidate to the bucket of its patch index.
  //! @returns true if the candidate was added, false if the bucket was full
  bool addCandidate( CandidatePatch patch );

  // Removes all candidates where property consumed is true.
  void removeConsumed();

  void clearCandidates()
  {
    candidates_map_.clear();
    size_ = 0;
  }

  void setDebugLogger( std::shared_ptr<WavefrontDebugLogger> logger )
  {
    debug_logger_ = std::move( logger );
  }

  const WavefrontIntegratorSettings &settings() const { return settings_; }

  std::optional<std::reference_wrapper<CandidateBucket>> getBucket( const PatchKey &key );

  std::optional<std::reference_wrapper<CandidateBucket>> getBucket( const MapIndex &index )
  {
    return getBucket( getPatchKey( index.row, index.col ) );
  }

  std::optional<std::reference_wrapper<const CandidateBucket>> getBucket( const PatchKey &key ) const;

  std::optional<std::reference_wrapper<const CandidateBucket>> getBucket( const MapIndex &index ) const
  {
    return getBucket( getPatchKey( index.row, index.col ) );
  }

private:
  bool tryEvictFor( const PatchKey &key, const CandidatePatch &patch );

  //! Adds the patch at the position that keeps the bucket sorted by ascending min.
  static void insertSorted( CandidateBucket &bucket, CandidatePatch &&patch );

  //! Restores the ascending min order, e.g., after the patch statistics were recomputed.
  static void sortBucket( CandidateBucket &bucket );

  WavefrontIntegratorSettings settings_;
  CandidateMap candidates_map_;
  std::shared_ptr<WavefrontDebugLogger> debug_logger_;
  Eigen::Index patch_size_cells_;
  double resolution_;
  size_t size_ = 0;
};

template<bool Const>
class CandidateManager::PatchIterator
{
  using MapIterator = std::conditional_t<Const, CandidateMap::const_iterator, CandidateMap::iterator>;
  using BucketIterator =
      std::conditional_t<Const, CandidateBucket::const_iterator, CandidateBucket::iterator>;

public:
  using iterator_category = std::forward_iterator_tag;
  using value_type = CandidatePatch;
  using difference_type = std::ptrdiff_t;
  using reference = std::conditional_t<Const, const CandidatePatch &, CandidatePatch &>;
  using pointer = std::conditional_t<Const, const CandidatePatch *, CandidatePatch *>;

  PatchIterator() = default;

  PatchIterator( MapIterator map_it, MapIterator map_end ) : map_it_( map_it ), map_end_( map_end )
  {
    skipEmptyBuckets();
  }

  reference operator*() const { return *bucket_it_; }

  pointer operator->() const { return &*bucket_it_; }

  PatchIterator &operator++()
  {
    if ( ++bucket_it_ == map_it_->second.end() ) {
      ++map_it_;
      skipEmptyBuckets();
    }
    return *this;
  }

  PatchIterator operator++( int )
  {
    PatchIterator result = *this;
    ++*this;
    return result;
  }

  bool operator==( const PatchIterator &other ) const
  {
    if ( map_it_ != other.map_it_ )
      return false;
    return map_it_ == map_end_ || bucket_it_ == other.bucket_it_;
  }

  bool operator!=( const PatchIterator &other ) const { return !( *this == other ); }

private:
  void skipEmptyBuckets()
  {
    while ( map_it_ != map_end_ && map_it_->second.empty() ) ++map_it_;
    if ( map_it_ != map_end_ )
      bucket_it_ = map_it_->second.begin();
  }

  MapIterator map_it_ = {};
  MapIterator map_end_ = {};
  BucketIterator bucket_it_ = {};
};
} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_CANDIDATE_MANAGER_HPP
