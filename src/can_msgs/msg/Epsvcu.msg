# EPS_VCU1 反馈 (CAN ID 0x214)
std_msgs/Header header
uint8 eps_enable        #电机使能状态   0x0：控制器禁止PWM输出  0x1：控制器使能PWM输出
uint8 eps_actual_mode   #电机实际运行模式  0x0：standby   0x1：转角控制   0x2：转矩控制    0x3：预留
uint8 eps_heartbeat     #心跳信号      0~15，每发送一次该数加1，从0至15循环
float64 eps_vbus_voltage   #母线电压      0.1-25.5V
float64 eps_actual_torque  #实际扭矩      -20-20Nm
float64 eps_actual_angle   #实际角度      -90-90°
uint8 eps_fault_code       #故障码
