//
// Created by stefan on 02.08.24.
//

#ifndef MAP_BAG_SUBSCRIPTION_HPP
#define MAP_BAG_SUBSCRIPTION_HPP

#include "map_bag/_internal/defs.hpp"

#include <functional>

namespace map_bag
{

class Subscription
{
public:
  using Ptr = std::unique_ptr<Subscription>;

  explicit Subscription( std::shared_ptr<const void> source,
                         std::function<void( Subscription * )> unsubscribe_callback );

  virtual ~Subscription();

  Subscription( const Subscription & ) = delete;
  Subscription &operator=( const Subscription & ) = delete;

private:
  std::shared_ptr<const void> source_;
  std::function<void( Subscription * )> unsubscribe_callback_;
};
} // namespace map_bag

#endif // SUBSCRIPTION_HPP
