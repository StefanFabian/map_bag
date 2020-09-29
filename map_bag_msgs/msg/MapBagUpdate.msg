std_msgs/Header header
# The id of the MapBagPublisher which should stay the same for the life of the publisher, a change of this id will make subscribers reload
uint64[4] publisher_id
# Counts up on each update message so the subscriber can notice if it got out of sync
int64 update_index
# The individual update entries in order
MapBagUpdateEntry[] entries
