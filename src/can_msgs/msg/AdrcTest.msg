# AdrcTest.msg - ADRC测试数据消息定义
builtin_interfaces/Time stamp

# ADRC控制器参数
float64 ref_signal      # 参考信号
float64 output_signal   # 系统输出
float64 error           # 控制误差
float64 control_input   # 控制输入
float64 eso_z1          # ESO状态1 - 估计系统输出
float64 eso_z2          # ESO状态2 - 估计总扰动
float64 eso_z3
float64 time            # 当前时间

# ADRC性能指标
float64 integral_error  # 积分误差
float64 tracking_error  # 跟踪误差
