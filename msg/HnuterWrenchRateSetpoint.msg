uint64 timestamp             # time since system start (microseconds)
uint64 timestamp_sample      # timestamp of the sensor/control sample this setpoint is based on

# Desired body-frame wrench derivative for HNUTER differential allocation.
float32[3] force_derivative  # N/s, body frame FRD
float32[3] torque_derivative # Nm/s, body frame FRD

# Raw jerk-level LQRI commands used to compute the wrench derivative.
float32[3] body_jerk         # m/s^3
float32[3] angular_jerk      # rad/s^3
