//
// Created by stefan on 07.09.24.
//

#include "map_bag/events/subscription.hpp"

namespace map_bag
{
Subscription::Subscription( std::shared_ptr<const void> source,
                            std::function<void( Subscription * )> unsubscribe_callback )
    : source_( std::move( source ) ), unsubscribe_callback_( std::move( unsubscribe_callback ) )
{
}

Subscription::~Subscription() { unsubscribe_callback_( this ); }
} // namespace map_bag
