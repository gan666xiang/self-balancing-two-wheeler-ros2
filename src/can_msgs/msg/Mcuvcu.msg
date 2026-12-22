# MCU_VCU(侧挂电机发送给整车控制器的信息)0x204,0x205
std_msgs/Header header

# MCU_VCU1(204->rwm)
uint8 rwm_enable_status        #电机使能状态       0x0：控制器禁止PWM输出   0x1：控制器使能PWM输出
uint8 rwm_direction_status     #电机方向状态       0x0：电机正转   0x1：电机反转
uint8 rwm_operation_mode       #电机实际运行模式    0x0：standby   0x1：转速控制   0x2：转矩控制    0x3：预留
uint8 rwm_heartbeat            #心跳信号           0~15，每发送一次该数加1，从0至15循环
float64 rwm_bus_voltage        #母线电压           0~255
int16 rwm_actual_rpm          #轮端实际转速 rpm，CAN解析节点已按减速比换算
float64 rwm_actual_torque      #轮端实际扭矩 Nm，CAN解析节点已按减速比换算，正扭矩为驱动，负扭矩为制动
float64 rwm_bus_current        #母线电流          -3000-3000A

# MCU_VCU2
uint8 rwm_fault_code           #电驱系统故障代码    0-255
int16 rwm_motor_temp           #电机温度          -40-210℃
int16 rwm_controller_temp      #电机控制器温度     -40-210℃
uint8 rwm_2_heartbeat          #心跳信号           0~15，每发送一次该数加1，从0至15循环

# Rear MCU_VCU1(208->rear)
uint8 rear_enable_status_208
uint8 rear_direction_status_208
uint8 rear_operation_mode_208
uint8 rear_heartbeat_208
float64 rear_bus_voltage_208
int16 rear_actual_rpm          #轮端实际转速 rpm，CAN解析节点已按减速比换算
float64 rear_actual_torque_208 #轮端实际扭矩 Nm，CAN解析节点已按减速比换算
float64 rear_bus_current

# Rear MCU_VCU2(209->rear)
uint8 rear_fault_code_209
int16 rear_motor_temp
int16 rear_controller_temp
uint8 rear_heartbeat_209
