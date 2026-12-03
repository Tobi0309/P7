# Asks frontier segmentation (and, through it, viewpoint optimization) for one full computation.
uint32 id
# Warm-up while still flying: everything is computed and kept, but no goal is chosen from the answer.
bool prefetch
# Where the next leg starts: the drone, or the current goal while approaching it.
geometry_msgs/Point origin
# Use the first map received at or after this time (node clock).
builtin_interfaces/Time not_before
