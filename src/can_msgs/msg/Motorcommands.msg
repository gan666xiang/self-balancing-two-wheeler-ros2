# msg/Motorcommands.msg
# 组合消息：包含 0x203 和 0x213 控制字段 + heartbeat
# 使用 PascalCase 命名，ROS2 会生成 Motorcommands 类

# ---- 0x203: 主电机，话题层使用轮端目标量，CAN发送节点转换为电机侧协议量 ----
bool rw_motor_enable
bool rw_motor_reverse
uint8 rw_motor_control_mode
int16 rw_motor_target_rpm      # 轮端目标转速 rpm
float32 rw_motor_target_torque # 轮端目标转矩 Nm
uint8 rw_motor_heartbeat   # 0~15

# ---- 0x213: 辅助电机 ----
bool eps_motor_enable
uint8 eps_motor_control_mode
float32 eps_motor_target_torque
float32 eps_motor_target_angle
uint8 eps_motor_heartbeat   # 0~15

# ---- 0x207: 后轮电机，话题层使用轮端目标量，CAN发送节点转换为电机侧协议量 ----
bool rear_motor_enable
bool rear_motor_reverse
uint8 rear_motor_control_mode
int16 rear_motor_target_rpm      # 轮端目标转速 rpm
float32 rear_motor_target_torque # 轮端目标转矩 Nm
uint8 rear_motor_heartbeat   # 0~15
