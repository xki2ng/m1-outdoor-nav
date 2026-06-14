# Motion Control Data (50Hz from robot SDK)
# Quaternion [w, x, y, z]
float32[4] quat
# Velocity in world frame [x, y, z] (m/s)
float32[3] v_world
# Position in world frame [x, y, z] (m)
float32[3] position
# Angular velocity in world frame [x, y, z] (rad/s)
float32[3] omega_world
# Velocity in body frame [x, y, z] (m/s)
float32[3] v_body
# Angular velocity in body frame [x, y, z] (rad/s)
float32[3] omega_body
# Timestamp (ns)
uint64 time_stamp
