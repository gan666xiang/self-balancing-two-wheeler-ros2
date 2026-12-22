# 自定义消息定义文件，用于发布phi_pi控制器的状态数据
# 包含phi_ref, phi_now, phi_error, phi_pi_integral, correction

float64 phi_ref     # 目标航向角
float64 phi_now     # 当前航向角
float64 phi_error   # 航向角误差
float64 phi_pi_integral # PI控制器积分项
float64 correction  # 控制校正值
builtin_interfaces/Time timestamp  # 时间戳
string frame_id     # 坐标系ID
