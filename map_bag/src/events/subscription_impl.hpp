//
// Created by stefan on 07.09.24.
//

#ifndef MAP_BAG_SUBSCRIPTION_IMPL_HPP
#define MAP_BAG_SUBSCRIPTION_IMPL_HPP

#include "map_bag/events/subscription.hpp"

namespace map_bag
{

template<typename T>
class SubscriptionImpl : public Subscription
{
public:
  using Ptr = std::unique_ptr<SubscriptionImpl<T>>;

  SubscriptionImpl( std::shared_ptr<const void> source,
                    const std::function<void( Subscription * )> &unsubscribe_callback, T callback )
      : Subscription( std::move( source ), unsubscribe_callback ), callback( std::move( callback ) )
  {
  }

  T callback;
};
} // namespace map_bag

#endif // MAP_BAG_SUBSCRIPTION_IMPL_HPP
