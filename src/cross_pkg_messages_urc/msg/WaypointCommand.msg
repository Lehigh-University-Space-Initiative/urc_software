# Mock waypoint decision, published by WaypointFollower for the Stage 1 arbiter.
std_msgs/Header header
geometry_msgs/Twist twist
# Zero means no usable GPS. A nonzero ID identifies one uninterrupted run of valid fixes.
uint64 fix_interval
