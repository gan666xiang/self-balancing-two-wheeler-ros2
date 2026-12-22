# 两路有符号纵向车速，仅用于观测对比，不改变控制器输入。
std_msgs/Header header
float64 u1  # 现有轮速估计，m/s；IMU蠕动模式下为现有滤波/静止判定后的结果
float64 u2  # 偏航角速度估计，m/s
bool u1_valid
bool u2_valid
float64 yaw_rate_rad_s
float64 yaw_bias_rad_s
float64 steer_angle_deg  # EPS反馈；使用前需确认其对应地面有效转角
