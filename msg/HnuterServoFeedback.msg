uint64 timestamp             # time since system start (microseconds)
uint64 timestamp_sample      # Gazebo joint-state sample time (microseconds)

# HNUTER servo order: rj2, lj2, rj1, lj1.
float32[4] position           # measured joint angle (rad)
float32[4] velocity           # measured joint angular velocity (rad/s)
uint8 valid_mask              # bit i is set when servo i is present in the sample
