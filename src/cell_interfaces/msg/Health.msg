builtin_interfaces/Time stamp
bool heartbeat_ok
float64 heartbeat_age         # seconds since the last heartbeat; -1 if there was none yet
bool sensor_ok
float64 sensor_age
uint8 device_state            # CANopen's numbers: 5 is operational
float64[6] position           # joints as the device reports them over CAN, in rad
float64[6] velocity
float64[6] temperature        # degrees Celsius
uint32 frames
uint32 bad_frames
