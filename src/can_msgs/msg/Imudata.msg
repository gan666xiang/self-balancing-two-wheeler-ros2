std_msgs/Header header

# 三轴加速度 (m/s²)，来自 PGN 0xFF34
float64 accel_x
float64 accel_y
float64 accel_z

# 三轴角速度 (rad/s)，来自 PGN 0xFF37
float64 gyro_x
float64 gyro_y
float64 gyro_z

# 欧拉角 (度)，来自 PGN 0xFF3D(横滚/俯仰) 与 PGN 0xFF41(航向 ±180°)
float64 roll   # 横滚
float64 pitch  # 俯仰
float64 yaw    # 航向(偏航)

# 由欧拉角计算得到的四元数 (用于与 sensor_msgs/Imu 兼容)
float64 quat_w
float64 quat_x
float64 quat_y
float64 quat_z
