# What the fault injector breaks, and for how long.
string SENSOR=sensor          # the block's position isn't published
string GRASP=grasp            # the suction cup doesn't hold, `count` times
string RESTART=restart        # the arm server is killed (it starts again by itself)
string HEARTBEAT=heartbeat    # the device sends nothing on the CAN bus
builtin_interfaces/Time stamp
string kind
float64 seconds
int32 count
