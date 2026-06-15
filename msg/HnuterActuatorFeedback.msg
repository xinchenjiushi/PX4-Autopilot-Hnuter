uint64 timestamp             # time since system start (microseconds)
uint64 timestamp_sample      # Gazebo joint-state sample time (microseconds)

# Rotor order: xyj1, xyj2, xyj3, xyj4, xyj5.
# Velocities are physical rotor angular velocities after undoing the simulation slowdown.
float32[5] rotor_velocity    # measured rotor angular velocity (rad/s)

# Servo order: rj2, lj2, rj1, lj1.
float32[4] servo_position    # measured joint angle (rad)
float32[4] servo_velocity    # measured joint angular velocity (rad/s)

uint8 rotor_valid_mask       # bit i is set when rotor i is present in the sample
uint8 servo_valid_mask       # bit i is set when servo i is present in the sample
