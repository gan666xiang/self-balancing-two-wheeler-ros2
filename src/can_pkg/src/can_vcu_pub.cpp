#include <can_pkg/can_vcu_pub.h>
#include <can_pkg/can_ins_pub.h>
#include <can_msgs/msg/imudata.hpp>
#include <can_msgs/msg/insdata.hpp>
#include <can_msgs/msg/epsvcu.hpp>
#include <can_msgs/msg/mcuvcu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <cmath>
#include <algorithm>
#include <cctype>
#include <fstream>
#include <string>
#include <unistd.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <rclcpp/rclcpp.hpp>
#include <cstdint>
#include <sys/ioctl.h>

//20位符号判断函数
int32_t sign_extend(uint32_t raw_unsigned){
    int32_t raw_signed;
    if (raw_unsigned & 0x00080000) {
    raw_signed = static_cast<int32_t>(raw_unsigned | 0xFFF00000);} 
    else {raw_signed = static_cast<int32_t>(raw_unsigned);}
    return raw_signed;
}

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
// 在此修改CAN接口
namespace
{
constexpr double kFrontMotorReductionRatio = 10.0;
constexpr double kRearMotorReductionRatio = 6.3;
constexpr char kRearCanInterface[] = "can0";
constexpr char kFrontCanInterface[] = "can1";
constexpr char kEpsCanInterface[] = "can2";
constexpr char kSensorCanInterface[] = "can3";
}  // namespace

static constexpr double CHAOKE_ACCEL_SCALE_G   = 0.00048828;
static constexpr double CHAOKE_G_TO_MPS2       = 9.80665;
static constexpr double CHAOKE_GYRO_SCALE_DEG  = 0.061035;
static constexpr double CHAOKE_DEG_TO_RAD      = M_PI / 180.0;
static constexpr double CHAOKE_ANGLE_SCALE     = 0.001;
static constexpr uint8_t CHAOKE_SA             = 0x08;   // 若设备源地址不是 0x08，就改这里

struct ChaokeImuState
{
    bool accel_received = false;
    bool gyro_received = false;
    bool roll_pitch_received = false;
    bool yaw_received = false;

    double accel_x = 0.0;
    double accel_y = 0.0;
    double accel_z = 0.0;

    double gyro_x = 0.0;
    double gyro_y = 0.0;
    double gyro_z = 0.0;

    double roll_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_deg = 0.0;
};

static void resetChaokeImuState(ChaokeImuState &state)
{
    state.accel_received = false;
    state.gyro_received = false;
    state.roll_pitch_received = false;
    state.yaw_received = false;

    state.accel_x = 0.0;
    state.accel_y = 0.0;
    state.accel_z = 0.0;

    state.gyro_x = 0.0;
    state.gyro_y = 0.0;
    state.gyro_z = 0.0;

    state.roll_deg = 0.0;
    state.pitch_deg = 0.0;
    state.yaw_deg = 0.0;
}

static uint32_t makeChaokeCanId(uint8_t pgn_ps, uint8_t sa)
{
    return 0x0CFF0000u | (static_cast<uint32_t>(pgn_ps) << 8) | (sa & 0xFF);
}

static int16_t parseInt16LE(const uint8_t *data, int offset)
{
    return static_cast<int16_t>(data[offset] | (data[offset + 1] << 8));
}

static int32_t parseInt32LE(const uint8_t *data, int offset)
{
    return static_cast<int32_t>(
        (data[offset]) |
        (data[offset + 1] << 8) |
        (data[offset + 2] << 16) |
        (static_cast<uint32_t>(data[offset + 3]) << 24)
    );
}

static void eulerToQuaternion(double roll_deg, double pitch_deg, double yaw_deg,
                              double &qw, double &qx, double &qy, double &qz)
{
    double r = roll_deg  * CHAOKE_DEG_TO_RAD * 0.5;
    double p = pitch_deg * CHAOKE_DEG_TO_RAD * 0.5;
    double y = yaw_deg   * CHAOKE_DEG_TO_RAD * 0.5;

    double cr = std::cos(r), sr = std::sin(r);
    double cp = std::cos(p), sp = std::sin(p);
    double cy = std::cos(y), sy = std::sin(y);

    qw = cr * cp * cy + sr * sp * sy;
    qx = sr * cp * cy - cr * sp * sy;
    qy = cr * sp * cy + sr * cp * sy;
    qz = cr * cp * sy - sr * sp * cy;
}

static bool parseChaokeImuFrame(const struct can_frame &frame,
    ChaokeImuState &state,
    sensor_msgs::msg::Imu &imu_msg,
    can_msgs::msg::Imudata &imu_custom_msg)
{
// 超核 IMU 走 29 位扩展帧
if (!(frame.can_id & CAN_EFF_FLAG)) {
return false;
}

uint32_t can_id = frame.can_id & CAN_EFF_MASK;

const uint32_t id_accel      = makeChaokeCanId(0x34, CHAOKE_SA);
const uint32_t id_gyro       = makeChaokeCanId(0x37, CHAOKE_SA);
const uint32_t id_roll_pitch = makeChaokeCanId(0x3D, CHAOKE_SA);
const uint32_t id_yaw        = makeChaokeCanId(0x41, CHAOKE_SA);

if (can_id == id_accel) {
if (frame.can_dlc < 6) return false;
state.accel_x = parseInt16LE(frame.data, 0) * CHAOKE_ACCEL_SCALE_G * CHAOKE_G_TO_MPS2;
state.accel_y = parseInt16LE(frame.data, 2) * CHAOKE_ACCEL_SCALE_G * CHAOKE_G_TO_MPS2;
state.accel_z = parseInt16LE(frame.data, 4) * CHAOKE_ACCEL_SCALE_G * CHAOKE_G_TO_MPS2;
state.accel_received = true;
}
else if (can_id == id_gyro) {
if (frame.can_dlc < 6) return false;
state.gyro_x = parseInt16LE(frame.data, 0) * CHAOKE_GYRO_SCALE_DEG * CHAOKE_DEG_TO_RAD;
state.gyro_y = parseInt16LE(frame.data, 2) * CHAOKE_GYRO_SCALE_DEG * CHAOKE_DEG_TO_RAD;
state.gyro_z = parseInt16LE(frame.data, 4) * CHAOKE_GYRO_SCALE_DEG * CHAOKE_DEG_TO_RAD;
state.gyro_received = true;
}
else if (can_id == id_roll_pitch) {
if (frame.can_dlc < 8) return false;
state.roll_deg  = parseInt32LE(frame.data, 0) * CHAOKE_ANGLE_SCALE;
state.pitch_deg = parseInt32LE(frame.data, 4) * CHAOKE_ANGLE_SCALE;
state.roll_pitch_received = true;
}
else if (can_id == id_yaw) {
if (frame.can_dlc < 8) return false;
state.yaw_deg = parseInt32LE(frame.data, 4) * CHAOKE_ANGLE_SCALE;
state.yaw_received = true;
}
else {
return false;
}

if (!(state.accel_received &&
state.gyro_received &&
state.roll_pitch_received &&
state.yaw_received)) {
return false;
}

imu_msg.linear_acceleration.x = state.accel_x;
imu_msg.linear_acceleration.y = state.accel_y;
imu_msg.linear_acceleration.z = state.accel_z;

imu_msg.angular_velocity.x = state.gyro_x;
imu_msg.angular_velocity.y = state.gyro_y;
imu_msg.angular_velocity.z = state.gyro_z;

double qw, qx, qy, qz;
eulerToQuaternion(state.roll_deg, state.pitch_deg, state.yaw_deg, qw, qx, qy, qz);

imu_msg.orientation.w = qw;
imu_msg.orientation.x = qx;
imu_msg.orientation.y = qy;
imu_msg.orientation.z = qz;

for (int i = 0; i < 9; ++i) {
imu_msg.linear_acceleration_covariance[i] = 0.0;
imu_msg.angular_velocity_covariance[i] = 0.0;
imu_msg.orientation_covariance[i] = 0.0;
}

imu_msg.linear_acceleration_covariance[0] = 0.01;
imu_msg.linear_acceleration_covariance[4] = 0.01;
imu_msg.linear_acceleration_covariance[8] = 0.01;

imu_msg.angular_velocity_covariance[0] = 0.001;
imu_msg.angular_velocity_covariance[4] = 0.001;
imu_msg.angular_velocity_covariance[8] = 0.001;

imu_msg.orientation_covariance[0] = 0.0001;
imu_msg.orientation_covariance[4] = 0.0001;
imu_msg.orientation_covariance[8] = 0.0001;

// 自定义 imu_data 话题内容
imu_custom_msg.accel_x = state.accel_x;
imu_custom_msg.accel_y = state.accel_y;
imu_custom_msg.accel_z = state.accel_z;

imu_custom_msg.gyro_x = state.gyro_x;
imu_custom_msg.gyro_y = state.gyro_y;
imu_custom_msg.gyro_z = state.gyro_z;

// 若要完全保持原始超核代码习惯，可保留 -2.5；
// 若不需要这个修正，就把下面这行改成 state.roll_deg
imu_custom_msg.roll  = state.roll_deg;
imu_custom_msg.pitch = state.pitch_deg;
imu_custom_msg.yaw   = state.yaw_deg;

imu_custom_msg.quat_w = qw;
imu_custom_msg.quat_x = qx;
imu_custom_msg.quat_y = qy;
imu_custom_msg.quat_z = qz;

resetChaokeImuState(state);
return true;
}

CanMessage204 parseCanMessage204(const struct can_frame &frame)
{
    CanMessage204 msg;

    uint8_t enable_status_raw = ((uint8_t)(frame.data[0]) & 0x01);
    msg.enable_status = static_cast<int>(enable_status_raw);

    uint8_t direction_status_raw = ((uint8_t)(frame.data[0] >> 1) & 0x01);
    msg.direction_status = static_cast<int>(direction_status_raw);

    uint8_t operation_mode_raw = ((uint8_t)(frame.data[0] >> 2) & 0x03);
    msg.operation_mode = static_cast<int>(operation_mode_raw);
    
    uint8_t heartbeat_raw = ((uint8_t)(frame.data[0] >> 4) & 0x0F);
    msg.heartbeat = static_cast<int>(heartbeat_raw);

    uint8_t bus_voltage_raw = ((uint8_t)(frame.data[1]));
    msg.bus_voltage = static_cast<double>(bus_voltage_raw) * 0.5;

    uint16_t actual_rpm_raw = (((uint8_t)frame.data[2] << 8) | (uint8_t)(frame.data[3]));
    msg.actual_rpm = static_cast<int16_t>(actual_rpm_raw) - 16000;

    uint16_t actual_torque_raw = (((uint8_t)frame.data[4] << 8) | (uint8_t)(frame.data[5]));
    msg.actual_torque = static_cast<double>(actual_torque_raw) * 1e-1 - 3000.0;

    uint16_t bus_current_raw = (((uint8_t)frame.data[6] << 8) | (uint8_t)(frame.data[7]));
    msg.bus_current = static_cast<double>(bus_current_raw) * 1e-1 - 3000.0;

    return msg;
}
CanMessage205 parseCanMessage205(const struct can_frame &frame)
{
    CanMessage205 msg;

    uint8_t fault_code_raw = ((uint8_t)(frame.data[0]));
    msg.fault_code = static_cast<uint8_t>(fault_code_raw);

    uint8_t motor_temp_raw = ((uint8_t)(frame.data[1]));
    msg.motor_temp = static_cast<int16_t>(motor_temp_raw) - 40;

    uint8_t controller_temp_raw = ((uint8_t)(frame.data[2]));
    msg.controller_temp = static_cast<int16_t>(controller_temp_raw) - 40;

    uint8_t heartbeat_raw = ((uint8_t)(frame.data[7]));
    msg.heartbeat = static_cast<int>(heartbeat_raw) ;
   
    return msg;
}
CanMessage208 parseCanMessage208(const struct can_frame &frame)
{
    CanMessage208 msg;

    msg.enable_status = static_cast<int>(frame.data[0] & 0x01);
    msg.direction_status = static_cast<int>((frame.data[0] >> 1) & 0x01);
    msg.operation_mode = static_cast<int>((frame.data[0] >> 2) & 0x03);
    msg.heartbeat = static_cast<int>((frame.data[0] >> 4) & 0x0F);
    msg.bus_voltage = static_cast<double>(frame.data[1]);

    uint16_t actual_rpm_raw = (static_cast<uint8_t>(frame.data[2]) << 8) |
                              static_cast<uint8_t>(frame.data[3]);
    msg.actual_rpm = static_cast<int16_t>(actual_rpm_raw) - 30000;

    uint16_t actual_torque_raw = (static_cast<uint8_t>(frame.data[4]) << 8) |
                                 static_cast<uint8_t>(frame.data[5]);
    msg.actual_torque = static_cast<double>(actual_torque_raw) * 0.1 - 3000.0;

    uint16_t bus_current_raw = (static_cast<uint8_t>(frame.data[6]) << 8) |
                               static_cast<uint8_t>(frame.data[7]);
    msg.bus_current = static_cast<double>(bus_current_raw) * 0.1 - 3000.0;

    return msg;
}
CanMessage209 parseCanMessage209(const struct can_frame &frame)
{
    CanMessage209 msg;

    msg.fault_code = static_cast<uint8_t>(frame.data[0]);
    msg.motor_temp = static_cast<int16_t>(static_cast<uint8_t>(frame.data[1])) - 40;
    msg.controller_temp = static_cast<int16_t>(static_cast<uint8_t>(frame.data[2])) - 40;
    msg.heartbeat = static_cast<int>(frame.data[7] & 0x0F);

    return msg;
}
// CanMessage174 parseCanMessage174(const struct can_frame &frame)
// {
//     CanMessage174 msg;
    
//     uint16_t yaw_rate_raw = (((uint8_t)frame.data[1] << 8) | (uint8_t)(frame.data[0]));
//     msg.yaw_rate = static_cast<double>(yaw_rate_raw) * 0.005 - 163.84;

//     uint8_t yaw_rate_status_raw = ((uint8_t)(frame.data[2] >> 4) & 0x0F);
//     msg.yaw_rate_status = static_cast<int>(yaw_rate_status_raw);

//     uint8_t cluster_status_raw = ((uint8_t)(frame.data[2] ) & 0x0F);
//     msg.cluster_status = static_cast<int>(cluster_status_raw);

//     uint8_t temperature_raw = ((uint8_t)(frame.data[3]));
//     msg.temperature = static_cast<int16_t>(temperature_raw) - 40;

//     uint16_t lateral_accel_raw = (((uint8_t)frame.data[5] << 8) | (uint8_t)(frame.data[4]));
//     msg.lateral_accel = static_cast<double>(lateral_accel_raw) * 0.00125 - 40.957;

//     uint8_t lateral_accel_status_raw = ((uint8_t)(frame.data[6] >> 4) & 0x0F);
//     msg.lateral_accel_status = static_cast<int>(lateral_accel_status_raw);

//     uint8_t message_counter_raw = ((uint8_t)(frame.data[6] ) & 0x0F);
//     msg.message_counter = static_cast<int>(message_counter_raw);

//     uint8_t crc_check_raw = ((uint8_t)(frame.data[7]));
//     msg.crc_check = static_cast<int>(crc_check_raw);
//     return msg;
// }
// CanMessage178 parseCanMessage178(const struct can_frame &frame)
// {
//     CanMessage178 msg;

//     uint16_t roll_rate_raw = (((uint8_t)frame.data[1] << 8) | (uint8_t)(frame.data[0]));
//     msg.roll_rate = static_cast<double>(roll_rate_raw)* 0.005 - 163.84;

//     uint8_t roll_rate_status_raw = ((uint8_t)(frame.data[2] >> 4) & 0x0F);
//     msg.roll_rate_status = static_cast<int>(roll_rate_status_raw);

//     uint8_t cluster_status_raw = ((uint8_t)(frame.data[2] ) & 0x0F);
//     msg.cluster_status = static_cast<int>(cluster_status_raw);

//     uint8_t diagnostic_byte_raw = ((uint8_t)(frame.data[3]));
//     msg.diagnostic_byte = static_cast<int>(diagnostic_byte_raw);

//     uint16_t longitudinal_accel_raw = (((uint8_t)frame.data[5] << 8) | (uint8_t)(frame.data[4]));
//     msg.longitudinal_accel = static_cast<double>(longitudinal_accel_raw)* 0.00125 - 40.957;

//     uint8_t longitudinal_accel_status_raw = ((uint8_t)(frame.data[6] >> 4) & 0x0F);
//     msg.longitudinal_accel_status = static_cast<int>(longitudinal_accel_status_raw);

//     uint8_t message_counter_raw = ((uint8_t)(frame.data[6] ) & 0x0F);
//     msg.message_counter = static_cast<int>(message_counter_raw);

//     uint8_t crc_check_raw = ((uint8_t)(frame.data[7]));
//     msg.crc_check = static_cast<int>(crc_check_raw);

//     return msg;
// }
// CanMessage17C parseCanMessage17C(const struct can_frame &frame)
// {
//     CanMessage17C msg;

//     uint16_t pitch_rate_raw = (((uint8_t)frame.data[1] << 8) | (uint8_t)(frame.data[0]));
//     msg.pitch_rate = static_cast<double>(pitch_rate_raw)* 0.005 - 163.84;

//     uint8_t pitch_rate_status_raw = ((uint8_t)(frame.data[2] >> 4) & 0x0F);
//     msg.pitch_rate_status = static_cast<int>(pitch_rate_status_raw);

//     uint8_t hardware_raw = ((uint8_t)(frame.data[2] ) & 0x0F);
//     msg.hardware = static_cast<int>(hardware_raw);

//     uint16_t vertical_accel_raw = (((uint8_t)frame.data[5] << 8) | (uint8_t)(frame.data[4]));
//     msg.vertical_accel = static_cast<double>(vertical_accel_raw)* 0.00125 - 40.957;

//     uint8_t vertical_accel_status_raw = ((uint8_t)(frame.data[6] >> 4) & 0x0F);
//     msg.vertical_accel_status = static_cast<int>(vertical_accel_status_raw);

//     uint8_t message_counter_raw = ((uint8_t)(frame.data[6] ) & 0x0F);
//     msg.message_counter = static_cast<int>(message_counter_raw);

//     uint8_t crc_check_raw = ((uint8_t)(frame.data[7]));
//     msg.crc_check = static_cast<int>(crc_check_raw);

//     return msg;
// }
CanMessage214 parseCanMessage214(const struct can_frame &frame)
{
    CanMessage214 msg;
    
    uint8_t enable_status_raw = ((uint8_t)(frame.data[0]) & 0x01);
    msg.enable_status = static_cast<int>(enable_status_raw);

    uint8_t operation_mode_raw = ((uint8_t)(frame.data[0] >> 2) & 0x03);
    msg.operation_mode = static_cast<int>(operation_mode_raw);

    uint8_t heartbeat_raw = ((uint8_t)(frame.data[0] >> 4) & 0x0F);
    msg.heartbeat = static_cast<int>(heartbeat_raw);

    uint8_t bus_voltage_raw = ((uint8_t)(frame.data[1]));
    msg.bus_voltage = static_cast<double>(bus_voltage_raw) * 1e-1;

    uint16_t actual_torque_raw = (((uint8_t)frame.data[2] << 8) | (uint8_t)(frame.data[3]));
    msg.actual_torque = static_cast<double>(actual_torque_raw) * 1e-2 - 300.0;

    uint16_t actual_angle_raw = (((uint8_t)frame.data[4] << 8) | (uint8_t)(frame.data[5]));
    msg.actual_angle = static_cast<double>(actual_angle_raw) * 1e-2 - 300.0;

    uint16_t fault_code_raw = ((uint8_t)(frame.data[6]));
    msg.fault_code = static_cast<uint8_t>(fault_code_raw);

    return msg;
}

CanMessage800 parseCanMessage800(const struct can_frame &frame)
{
    CanMessage800 msg;
    
    uint16_t WeekTime_raw = ((uint8_t)frame.data[0] << 8 | (uint8_t)(frame.data[1]));
    msg.WeekTime = static_cast<uint16_t>(WeekTime_raw);
   
    uint32_t GpsTime_raw = (((uint8_t)frame.data[2] << 24)   | 
                           ((uint8_t)frame.data[3] << 16)   |
                           ((uint8_t)frame.data[4] << 8)    |
                            (uint8_t)(frame.data[5]));
    msg.GpsTime = static_cast<uint32_t>(GpsTime_raw) * 1e-3;

    return msg;
}
CanMessage801 parseCanMessage801(const struct can_frame &frame)
{
    CanMessage801 msg;
    
    uint32_t AngRateRawX_raw_unsigned = (((uint8_t)(frame.data[0])  << 12)             |
                                        ((uint8_t)frame.data[1]  <<  4)             | 
                                        ((uint8_t)frame.data[2] >> 4 & 0x0F));
    int32_t AngRateRawX_raw = sign_extend(AngRateRawX_raw_unsigned);
    msg.AngRateRawX = static_cast<double>(AngRateRawX_raw) * 1e-2;

    uint32_t AngRateRawY_raw_unsigned = ((((uint8_t)(frame.data[2]) & 0x0F) << 16 )    |
                                        ((uint8_t)frame.data[3] << 8 )              | 
                                        ((uint8_t)frame.data[4] ));
    int32_t AngRateRawY_raw = sign_extend(AngRateRawY_raw_unsigned);
    msg.AngRateRawY = static_cast<double>(AngRateRawY_raw) * 1e-2;
    
    uint32_t AngRateRawZ_raw_unsigned = (((uint8_t)(frame.data[5]) << 12)            |
                                        ((uint8_t)frame.data[6] << 4)               | 
                                        ((uint8_t)frame.data[7] >> 4 & 0x0F ));
    int32_t AngRateRawZ_raw = sign_extend(AngRateRawZ_raw_unsigned);                         
    msg.AngRateRawZ = static_cast<double>(AngRateRawZ_raw) * 1e-2;
 
    return msg;
}
CanMessage802 parseCanMessage802(const struct can_frame &frame)
{
    CanMessage802 msg;
    
    uint32_t AccelRawX_raw_unsigned = (((uint8_t)(frame.data[0]) << 12)            |
                                      ((uint8_t)frame.data[1] << 4)               | 
                                      ((uint8_t)frame.data[2] >> 4 & 0x0F ));
    int32_t AccelRawX_raw = sign_extend(AccelRawX_raw_unsigned);
    msg.AccelRawX = static_cast<double>(AccelRawX_raw) * 1e-4;

    uint32_t AccelRawY_raw_unsigned = ((((uint8_t)(frame.data[2]) & 0x0F) << 16 )    |
                                      ((uint8_t)frame.data[3] << 8 )              | 
                                      ((uint8_t)frame.data[4] ));
    int32_t AccelRawY_raw = sign_extend(AccelRawY_raw_unsigned);
    msg.AccelRawY = static_cast<double>(AccelRawY_raw) * 1e-4;
    
    uint32_t AccelRawZ_raw_unsigned = (((uint8_t)(frame.data[5]) << 12)            |
                                      ((uint8_t)frame.data[6] << 4)               | 
                                      ((uint8_t)frame.data[7] >> 4 & 0x0F ));
    int32_t AccelRawZ_raw = sign_extend(AccelRawZ_raw_unsigned);
    msg.AccelRawZ = static_cast<double>(AccelRawZ_raw) * 1e-4;
 
    return msg;
}
CanMessage805 parseCanMessage805(const struct can_frame &frame)
{
    CanMessage805 msg;
    
    int32_t PosAlt_raw =  ((uint8_t)frame.data[0] << 24)     | 
                            ((uint8_t)frame.data[1] << 16)   |
                            ((uint8_t)frame.data[2] << 8 )   |
                            ((uint8_t)frame.data[3]);
    msg.PosAlt = static_cast<double>(PosAlt_raw) * 1e-4;

    return msg;
}
CanMessage806 parseCanMessage806(const struct can_frame &frame)
{
    CanMessage806 msg;
    
    uint32_t PosESigma_raw = (((uint8_t)frame.data[0]  << 12)             |
                               ((uint8_t)frame.data[1]  <<  4)             | 
                               (((uint8_t)frame.data[2]) >> 4 & 0x0F));
    msg.PosESigma = static_cast<double>(PosESigma_raw) * 1e-4;

    uint32_t PosNSigma_raw = ((((uint8_t)frame.data[2] & 0x0F) << 16 )    |
                               ((uint8_t)frame.data[3] << 8 )              | 
                               (((uint8_t)frame.data[4] )));
    msg.PosNSigma = static_cast<double>(PosNSigma_raw) * 1e-4;
    
    uint32_t PosUSigma_raw = (((uint8_t)(frame.data[5]) << 12)            |
                               ((uint8_t)frame.data[6] << 4)               | 
                               ((uint8_t)frame.data[7] >> 4 & 0x0F ));
    msg.PosUSigma = static_cast<double>(PosUSigma_raw) * 1e-4;
 
    return msg;
}
CanMessage807 parseCanMessage807(const struct can_frame &frame)
{
    CanMessage807 msg;

    int16_t VelE_raw = (((uint8_t)frame.data[0] << 8) | (uint8_t)(frame.data[1]));
    msg.VelE = static_cast<double>(VelE_raw) * 1e-2;

    int16_t VelN_raw = (((uint8_t)frame.data[2] << 8) | (uint8_t)(frame.data[3]));
    msg.VelN = static_cast<double>(VelN_raw) * 1e-2;

    int16_t VelU_raw = (((uint8_t)frame.data[4] << 8) | (uint8_t)(frame.data[5]));
    msg.VelU = static_cast<double>(VelU_raw) * 1e-2;

    int16_t Vel_raw = (((uint8_t)frame.data[6] << 8) |  (uint8_t)(frame.data[7]));
    msg.Vel = static_cast<double>(Vel_raw) * 1e-2;

    return msg;
}
CanMessage808 parseCanMessage808(const struct can_frame &frame)
{
    CanMessage808 msg;
    
    uint16_t VelESigma_raw = ((uint8_t)(frame.data[0] << 8) |  (uint8_t)(frame.data[1]));
    msg.VelESigma = static_cast<double>(VelESigma_raw) * 1e-3;

    uint16_t VelNSigma_raw = ((uint8_t)(frame.data[2] << 8) |  (uint8_t)(frame.data[3]));
    msg.VelNSigma = static_cast<double>(VelNSigma_raw) * 1e-3;

    uint16_t VelUSigma_raw = ((uint8_t)(frame.data[4] << 8) |  (uint8_t)(frame.data[5]));
    msg.VelUSigma = static_cast<double>(VelUSigma_raw) * 1e-3;

    uint16_t VelSigma_raw = ((uint8_t)(frame.data[6] << 8) |  (uint8_t)(frame.data[7]));
    msg.VelSigma = static_cast<double>(VelSigma_raw) * 1e-3;

    return msg;
}
CanMessage809 parseCanMessage809(const struct can_frame &frame)
{
    CanMessage809 msg;
    
    uint32_t AccelX_raw_unsigned = (((uint8_t)(frame.data[0]) << 12)            |
                                      ((uint8_t)frame.data[1] << 4)               | 
                                      ((uint8_t)frame.data[2] >> 4 & 0x0F ));
    int32_t AccelX_raw = sign_extend(AccelX_raw_unsigned);
    msg.AccelX = static_cast<double>(AccelX_raw) * 1e-4;

    uint32_t AccelY_raw_unsigned = ((((uint8_t)(frame.data[2]) & 0x0F) << 16 )    |
                                      ((uint8_t)frame.data[3] << 8 )              | 
                                      ((uint8_t)frame.data[4] ));
    int32_t AccelY_raw = sign_extend(AccelY_raw_unsigned);
    msg.AccelY = static_cast<double>(AccelY_raw) * 1e-4;
    
    uint32_t AccelZ_raw_unsigned = (((uint8_t)(frame.data[5]) << 12)            |
                                      ((uint8_t)frame.data[6] << 4)               | 
                                      ((uint8_t)frame.data[7] >> 4 & 0x0F ));
    int32_t AccelZ_raw = sign_extend(AccelZ_raw_unsigned);
    msg.AccelZ = static_cast<double>(AccelZ_raw) * 1e-4;

    return msg;
}
CanMessage810 parseCanMessage810(const struct can_frame &frame)
{
    CanMessage810 msg;

    uint16_t AngleHeading_raw = (((uint8_t)frame.data[0] << 8) | (uint8_t)(frame.data[1]));
    msg.AngleHeading = static_cast<double>(AngleHeading_raw) * 1e-2;

    int16_t AnglePitch_raw = (((uint8_t)frame.data[2] << 8) |  (uint8_t)(frame.data[3]));
    msg.AnglePitch = static_cast<double>(AnglePitch_raw) * 1e-2;

    int16_t AngleRoll_raw = (((uint8_t)frame.data[4] << 8) |  (uint8_t)(frame.data[5]));
    msg.AngleRoll = static_cast<double>(AngleRoll_raw) * 1e-2;
    return msg;
}
CanMessage811 parseCanMessage811(const struct can_frame &frame)
{
    CanMessage811 msg;
    
    uint32_t AngleHeadingSigma_raw = (((uint8_t)(frame.data[0]) << 12)            |
                                      ((uint8_t)frame.data[1] << 4)               | 
                                      ((uint8_t)frame.data[2] >> 4 & 0x0F ));
    msg.AngleHeadingSigma = static_cast<double>(AngleHeadingSigma_raw) * 1e-4;

    uint32_t AnglePitchSigma_raw = ((((uint8_t)(frame.data[2]) & 0x0F) << 16 )    |
                                      ((uint8_t)frame.data[3] << 8 )              | 
                                      ((uint8_t)frame.data[4] ));
    msg.AnglePitchSigma = static_cast<double>(AnglePitchSigma_raw) * 1e-4;
    
    uint32_t AngleRollSigma_raw = (((uint8_t)(frame.data[5]) << 12)            |
                                      ((uint8_t)frame.data[6] << 4)               | 
                                      ((uint8_t)frame.data[7] >> 4 & 0x0F ));
    msg.AngleRollSigma = static_cast<double>(AngleRollSigma_raw) * 1e-4;

    return msg;
}
CanMessage812 parseCanMessage812(const struct can_frame &frame)
{
    CanMessage812 msg;
    
    uint32_t AngRateX_raw_unsigned = (((uint8_t)frame.data[0]  << 12)             |
                                     ((uint8_t)frame.data[1]  <<  4)             | 
                                     (((uint8_t)frame.data[2]) >> 4 & 0x0F));
    int32_t AngRateX_raw = sign_extend(AngRateX_raw_unsigned);
    msg.AngRateX = static_cast<double>(AngRateX_raw) * 1e-2;

    uint32_t AngRateY_raw_unsigned = ((((uint8_t)frame.data[2] & 0x0F) << 16 )    |
                                     ((uint8_t)frame.data[3] << 8 )              | 
                                     (((uint8_t)frame.data[4] )));
    int32_t AngRateY_raw = sign_extend(AngRateY_raw_unsigned);
    msg.AngRateY = static_cast<double>(AngRateY_raw) * 1e-2;
    
    uint32_t AngRateZ_raw_unsigned = (((uint8_t)(frame.data[5]) << 12)            |
                                     ((uint8_t)frame.data[6] << 4)               | 
                                     ((uint8_t)frame.data[7] >> 4 & 0x0F ));
    int32_t AngRateZ_raw = sign_extend(AngRateZ_raw_unsigned);
    msg.AngRateZ = static_cast<double>(AngRateZ_raw) * 1e-2;

    return msg;
}
CanMessage813 parseCanMessage813(const struct can_frame &frame)
{
    CanMessage813 msg;

    // 修复左移溢出警告，先转换为更大的整数类型再移位
    int64_t PosLon_raw =  ((uint64_t)frame.data[0] << 56)    | 
                            ((uint64_t)frame.data[1] << 48)   |
                            ((uint64_t)frame.data[2] << 40)   |
                            ((uint64_t)frame.data[3] << 32)   |
                            ((uint64_t)frame.data[4] << 24)   | 
                            ((uint64_t)frame.data[5] << 16)   |
                            ((uint64_t)frame.data[6] << 8 )   |
                            ((uint64_t)frame.data[7]);
    msg.PosLon = static_cast<double>(PosLon_raw) * 1e-8;

    return msg;
}

CanMessage814 parseCanMessage814(const struct can_frame &frame)
{
    CanMessage814 msg;

    // 修复左移溢出警告，先转换为更大的整数类型再移位
    int64_t PosLat_raw =  ((uint64_t)frame.data[0] << 56)    | 
                            ((uint64_t)frame.data[1] << 48)   |
                            ((uint64_t)frame.data[2] << 40)   |
                            ((uint64_t)frame.data[3] << 32)   |
                            ((uint64_t)frame.data[4] << 24)   | 
                            ((uint64_t)frame.data[5] << 16)   |
                            ((uint64_t)frame.data[6] << 8 )   |
                            ((uint64_t)frame.data[7]);
    msg.PosLat = static_cast<double>(PosLat_raw) * 1e-8;

    return msg;
}

static std::string trimCopy(const std::string &value)
{
    const auto begin = value.find_first_not_of(" \t\r\n\"'");
    if (begin == std::string::npos) {
        return "";
    }
    const auto end = value.find_last_not_of(" \t\r\n\"'");
    return value.substr(begin, end - begin + 1);
}

static std::string normalizeMode(std::string value)
{
    value = trimCopy(value);
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

static std::string loadCan3SensorModeFromYaml(const std::string &file_path)
{
    std::ifstream file(file_path);
    if (!file.is_open()) {
        return "";
    }

    std::string line;
    std::string legacy_mode;
    while (std::getline(file, line)) {
        const auto comment_pos = line.find('#');
        if (comment_pos != std::string::npos) {
            line = line.substr(0, comment_pos);
        }

        const auto colon_pos = line.find(':');
        if (colon_pos == std::string::npos) {
            continue;
        }

        const std::string key = trimCopy(line.substr(0, colon_pos));
        if (key == "CAN3_SENSOR_MODE") {
            const std::string mode = normalizeMode(line.substr(colon_pos + 1));
            if (mode == "imu" || mode == "ins") {
                return mode;
            }
        } else if (key == "CAN5_SENSOR_MODE") {
            const std::string mode = normalizeMode(line.substr(colon_pos + 1));
            if (mode == "imu" || mode == "ins") {
                legacy_mode = mode;
            }
        }
    }

    return legacy_mode;
}

static bool parseInsFrame(const struct can_frame &frame,
                          can_msgs::msg::Insdata &Ins_Data,
                          bool &flag_800,
                          bool &flag_801,
                          bool &flag_802,
                          bool &flag_805,
                          bool &flag_806,
                          bool &flag_807,
                          bool &flag_808,
                          bool &flag_809,
                          bool &flag_810,
                          bool &flag_811,
                          bool &flag_812,
                          bool &flag_813,
                          bool &flag_814)
{
    if (frame.can_id == 0x320){
        CanMessage800 parsed_msg_800 = parseCanMessage800(frame);
        Ins_Data.weektime = parsed_msg_800.WeekTime;
        Ins_Data.gpstime = parsed_msg_800.GpsTime;
        flag_800 = true;
    }
    else if (frame.can_id == 0x321){
        CanMessage801 parsed_msg_801 = parseCanMessage801(frame);
        Ins_Data.angraterawx = parsed_msg_801.AngRateRawX;
        Ins_Data.angraterawy = parsed_msg_801.AngRateRawY;
        Ins_Data.angraterawz = parsed_msg_801.AngRateRawZ;
        flag_801 = true;
    }
    else if (frame.can_id == 0x322){
        CanMessage802 parsed_msg_802 = parseCanMessage802(frame);
        Ins_Data.accelrawx = parsed_msg_802.AccelRawX;
        Ins_Data.accelrawy = parsed_msg_802.AccelRawY;
        Ins_Data.accelrawz = parsed_msg_802.AccelRawZ;
        flag_802 = true;
    }
    else if (frame.can_id == 0x325){
        CanMessage805 parsed_msg_805 = parseCanMessage805(frame);
        Ins_Data.posalt = parsed_msg_805.PosAlt;
        flag_805 = true;
    }
    else if (frame.can_id == 0x326){
        CanMessage806 parsed_msg_806 = parseCanMessage806(frame);
        Ins_Data.posesigma = parsed_msg_806.PosESigma;
        Ins_Data.posnsigma = parsed_msg_806.PosNSigma;
        Ins_Data.posusigma = parsed_msg_806.PosUSigma;
        flag_806 = true;
    }
    else if (frame.can_id == 0x327){
        CanMessage807 parsed_msg_807 = parseCanMessage807(frame);
        Ins_Data.vele = parsed_msg_807.VelE;
        Ins_Data.veln = parsed_msg_807.VelN;
        Ins_Data.velu = parsed_msg_807.VelU;
        Ins_Data.vel = parsed_msg_807.Vel;
        flag_807 = true;
    }
    else if (frame.can_id == 0x328){
        CanMessage808 parsed_msg_808 = parseCanMessage808(frame);
        Ins_Data.velesigma = parsed_msg_808.VelESigma;
        Ins_Data.velnsigma = parsed_msg_808.VelNSigma;
        Ins_Data.velusigma = parsed_msg_808.VelUSigma;
        Ins_Data.velsigma = parsed_msg_808.VelSigma;
        flag_808 = true;
    }
    else if (frame.can_id == 0x329){
        CanMessage809 parsed_msg_809 = parseCanMessage809(frame);
        Ins_Data.accelx = parsed_msg_809.AccelX;
        Ins_Data.accely = parsed_msg_809.AccelY;
        Ins_Data.accelz = parsed_msg_809.AccelZ;
        flag_809 = true;
    }
    else if (frame.can_id == 0x32A){
        CanMessage810 parsed_msg_810 = parseCanMessage810(frame);
        Ins_Data.angleheading = parsed_msg_810.AngleHeading;
        Ins_Data.anglepitch = parsed_msg_810.AnglePitch;
        Ins_Data.angleroll = parsed_msg_810.AngleRoll;
        flag_810 = true;
    }
    else if (frame.can_id == 0x32B){
        CanMessage811 parsed_msg_811 = parseCanMessage811(frame);
        Ins_Data.angleheadingsigma = parsed_msg_811.AngleHeadingSigma;
        Ins_Data.anglepitchsigma = parsed_msg_811.AnglePitchSigma;
        Ins_Data.anglerollsigma = parsed_msg_811.AngleRollSigma;
        flag_811 = true;
    }
    else if (frame.can_id == 0x32C){
        CanMessage812 parsed_msg_812 = parseCanMessage812(frame);
        Ins_Data.angratex = parsed_msg_812.AngRateX;
        Ins_Data.angratey = parsed_msg_812.AngRateY;
        Ins_Data.angratez = parsed_msg_812.AngRateZ;
        flag_812 = true;
    }
    else if (frame.can_id == 0x32D){
        CanMessage813 parsed_msg_813 = parseCanMessage813(frame);
        Ins_Data.poslon = parsed_msg_813.PosLon;
        flag_813 = true;
    }
    else if (frame.can_id == 0x32E){
        CanMessage814 parsed_msg_814 = parseCanMessage814(frame);
        Ins_Data.poslat = parsed_msg_814.PosLat;
        flag_814 = true;
    }
    else {
        return false;
    }

    return true;
}

int main(int argc, char* argv[]) 
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("data_pub_node");

    const std::string interface_name0 = kRearCanInterface;
    const std::string interface_name1 = kFrontCanInterface;
    const std::string interface_name2 = kEpsCanInterface;
    const std::string interface_name3 = kSensorCanInterface;
    const std::string param_file_path = node->declare_parameter<std::string>(
        "param_file_path", "");

    std::string selected_sensor_mode = "imu";
    if (!param_file_path.empty()) {
        const auto file_sensor_mode = loadCan3SensorModeFromYaml(param_file_path);
        if (!file_sensor_mode.empty()) {
            selected_sensor_mode = file_sensor_mode;
        } else {
            RCLCPP_WARN(node->get_logger(),
                        "No valid sensor mode found in parameter file: %s",
                        param_file_path.c_str());
        }
    }
    if (selected_sensor_mode != "imu" && selected_sensor_mode != "ins") {
        RCLCPP_WARN(node->get_logger(),
                    "Invalid sensor mode '%s', fallback to imu",
                    selected_sensor_mode.c_str());
        selected_sensor_mode = "imu";
    }

    int s0,s1,s2,s3;
    struct sockaddr_can addr0, addr1 ,addr2 ,addr3;
    struct ifreq ifr0{}, ifr1{}, ifr2{}, ifr3{};
    struct can_frame frame;
    fd_set readfds;  // 添加readfds变量声明

    // 创建CAN套接字
    if ((s0 = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
        perror("Error while opening socket");
        return -1;
    }

    if ((s1 = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
        perror("Error while opening socket");
        return -1;
    }
    
    if ((s2 = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
        perror("Error while opening socket");
        return -1;
    }

    if ((s3 = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
        perror("Error while opening socket");
        return -1;
    }

    // 设置CAN接口名称
    strncpy(ifr0.ifr_name, interface_name0.c_str(), IFNAMSIZ - 1);
    if (ioctl(s0, SIOCGIFINDEX, &ifr0) < 0) {
        perror("Error getting interface index");
        fprintf(stderr, "Make sure the CAN interface '%s' exists and is up.\n", interface_name0.c_str());
        fprintf(stderr, "You can check available interfaces with 'candump -l'\n");
        return -1;
    }

    strncpy(ifr1.ifr_name, interface_name1.c_str(), IFNAMSIZ - 1);
    if (ioctl(s1, SIOCGIFINDEX, &ifr1) < 0) {
        perror("Error getting interface index");
        fprintf(stderr, "Make sure the CAN interface '%s' exists and is up.\n", interface_name1.c_str());
        fprintf(stderr, "You can check available interfaces with 'candump -l'\n");
        return -1;
    }

    strncpy(ifr2.ifr_name, interface_name2.c_str(), IFNAMSIZ - 1);
    if (ioctl(s2, SIOCGIFINDEX, &ifr2) < 0) {
        perror("Error getting interface index");
        fprintf(stderr, "Make sure the CAN interface '%s' exists and is up.\n", interface_name2.c_str());
        fprintf(stderr, "You can check available interfaces with 'candump -l'\n");
        return -1;
    }

    strncpy(ifr3.ifr_name, interface_name3.c_str(), IFNAMSIZ - 1);
    if (ioctl(s3, SIOCGIFINDEX, &ifr3) < 0) {
        perror("Error getting interface index");
        fprintf(stderr, "Make sure the CAN interface '%s' exists and is up.\n", interface_name3.c_str());
        fprintf(stderr, "You can check available interfaces with 'candump -l'\n");
        return -1;
    }
    
    // 绑定套接字到CAN接口
    addr0.can_family = AF_CAN;
    addr0.can_ifindex = ifr0.ifr_ifindex;

    addr1.can_family = AF_CAN;
    addr1.can_ifindex = ifr1.ifr_ifindex;

    addr2.can_family = AF_CAN;
    addr2.can_ifindex = ifr2.ifr_ifindex;

    addr3.can_family = AF_CAN;
    addr3.can_ifindex = ifr3.ifr_ifindex;
    
    if (bind(s0, (struct sockaddr *)&addr0, sizeof(addr0)) < 0) {
        perror("Error in socket bind");
        fprintf(stderr, "Failed to bind to interface '%s'\n", interface_name0.c_str());
        return -1;
    }

    if (bind(s1, (struct sockaddr *)&addr1, sizeof(addr1)) < 0) {
        perror("Error in socket bind");
        fprintf(stderr, "Failed to bind to interface '%s'\n", interface_name1.c_str());
        return -1;
    }

    // 修复语法错误：添加缺失的右括号和修正比较运算符的位置
    if (bind(s2, (struct sockaddr *)&addr2, sizeof(addr2)) < 0) {
        perror("Error in socket bind");
        fprintf(stderr, "Failed to bind to interface '%s'\n", interface_name2.c_str());
        return -1;
    }

    if (bind(s3, (struct sockaddr *)&addr3, sizeof(addr3)) < 0) {
        perror("Error in socket bind");
        fprintf(stderr, "Failed to bind to interface '%s'\n", interface_name3.c_str());
        return -1;
    }
    
    printf("Successfully bound to %s, %s, %s, %s. CAN3 mode: %s\n",
           interface_name0.c_str(), interface_name1.c_str(),
           interface_name2.c_str(), interface_name3.c_str(),
           selected_sensor_mode.c_str());
    printf("Press Ctrl+C to stop.\n\n");

    bool flag_800=false;
    bool flag_801=false;
    bool flag_802=false;
    bool flag_805=false;
    bool flag_806=false;
    bool flag_807=false;
    bool flag_808=false;
    bool flag_809=false;
    bool flag_810=false;
    bool flag_811=false;
    bool flag_812=false;  
    bool flag_813=false;
    bool flag_814=false; 

    //发布话题
    // auto imu_data_pub = node->create_publisher<can_msgs::msg::Imudata>("imu_data", 10);
    auto Ins_data_pub = node->create_publisher<can_msgs::msg::Insdata>("ins_data", 10);
    auto eps_data_pub = node->create_publisher<can_msgs::msg::Epsvcu>("eps/data", 10);
    auto mcu_data_pub = node->create_publisher<can_msgs::msg::Mcuvcu>("mcu/data", 10);
    // 独立发布未取整的后轮轮端 RPM，避免兼容旧 mcu/data 消息的同时损失低速分辨率。
    auto rear_wheel_rpm_pub =
        node->create_publisher<std_msgs::msg::Float64>("rear_wheel_rpm", 10);
    // imu/data为标准话题，imu_data为自定义话题，后者带有姿态角
    auto chaoke_imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    auto chaoke_imu_data_pub = node->create_publisher<can_msgs::msg::Imudata>("imu_data", 10);
    //创建msg
    // can_msgs::msg::Imudata Imu_Data;
    // Imu_Data_initial (Imu_Data);

    can_msgs::msg::Insdata Ins_Data;
    Ins_Data_initial (Ins_Data);

    can_msgs::msg::Epsvcu Eps_Vcu_Data;
    Eps_Vcu_Data_initial(Eps_Vcu_Data);

    can_msgs::msg::Mcuvcu Mcu_Vcu_Data;
    Mcu_Vcu_Data_initial(Mcu_Vcu_Data);

    sensor_msgs::msg::Imu Chaoke_Imu_Data;
    ChaokeImuState chaoke_imu_state;
    can_msgs::msg::Imudata Chaoke_Imu_Custom_Data;
    resetChaokeImuState(chaoke_imu_state);

    int loopRate = 100;

    rclcpp::WallRate loop_rate(1000 / loopRate);

    //主循环
    while (rclcpp::ok()) 
     { 
        FD_ZERO(&readfds);
        FD_SET(s0, &readfds);
        FD_SET(s1, &readfds);
        FD_SET(s2, &readfds);
        FD_SET(s3, &readfds);

        int max_fd = s0;
        if (s1 > max_fd) max_fd = s1;
        if (s2 > max_fd) max_fd = s2;
        if (s3 > max_fd) max_fd = s3;
        
        // Use select to wait for data on either socket
        if (select(max_fd + 1, &readfds, NULL, NULL, NULL) < 0) {
            perror("select error");
            break;
        }
        
        if (FD_ISSET(s1, &readfds)) {
            ssize_t nbytes = read(s1, &frame, sizeof(struct can_frame));
            if (nbytes > 0) {   
                if (frame.can_id == 0x204){
                    CanMessage204 parsed_msg_204 = parseCanMessage204(frame);
                    Mcu_Vcu_Data.rwm_enable_status = parsed_msg_204.enable_status;
                    Mcu_Vcu_Data.rwm_direction_status = parsed_msg_204.direction_status;
                    Mcu_Vcu_Data.rwm_operation_mode = parsed_msg_204.operation_mode;
                    Mcu_Vcu_Data.rwm_heartbeat = parsed_msg_204.heartbeat;
                    Mcu_Vcu_Data.rwm_bus_voltage = parsed_msg_204.bus_voltage;
                    Mcu_Vcu_Data.rwm_actual_rpm = parsed_msg_204.actual_rpm;
                    Mcu_Vcu_Data.rwm_actual_torque = parsed_msg_204.actual_torque;
                    Mcu_Vcu_Data.rwm_bus_current = parsed_msg_204.bus_current;

                    Mcu_Vcu_Data.header.stamp = node->now();
                    Mcu_Vcu_Data.header.frame_id = "mcu_link";
                    mcu_data_pub->publish(Mcu_Vcu_Data);
                }
                else if (frame.can_id == 0x205){
                    CanMessage205 parsed_msg_205 = parseCanMessage205(frame);

                    Mcu_Vcu_Data.rwm_fault_code = parsed_msg_205.fault_code;
                    Mcu_Vcu_Data.rwm_motor_temp = parsed_msg_205.motor_temp;
                    Mcu_Vcu_Data.rwm_controller_temp = parsed_msg_205.controller_temp;
                    Mcu_Vcu_Data.rwm_2_heartbeat = parsed_msg_205.heartbeat;

                    Mcu_Vcu_Data.header.stamp = node->now();
                    Mcu_Vcu_Data.header.frame_id = "mcu_link";
                    mcu_data_pub->publish(Mcu_Vcu_Data);
                }
            }
        }
        
        if (FD_ISSET(s2, &readfds)) 
        {
            ssize_t nbytes = read(s2, &frame, sizeof(struct can_frame));
            if (nbytes > 0) {
                if (frame.can_id == 0x214){
                    CanMessage214 parsed_msg_214 = parseCanMessage214(frame);

                    Eps_Vcu_Data.eps_enable = static_cast<uint8_t>(parsed_msg_214.enable_status);
                    Eps_Vcu_Data.eps_actual_mode = static_cast<uint8_t>(parsed_msg_214.operation_mode);
                    Eps_Vcu_Data.eps_heartbeat = static_cast<uint8_t>(parsed_msg_214.heartbeat);
                    Eps_Vcu_Data.eps_vbus_voltage = parsed_msg_214.bus_voltage;
                    Eps_Vcu_Data.eps_actual_torque = parsed_msg_214.actual_torque;
                    Eps_Vcu_Data.eps_actual_angle = parsed_msg_214.actual_angle;
                    Eps_Vcu_Data.eps_fault_code = parsed_msg_214.fault_code;

                    Eps_Vcu_Data.header.stamp = node->now();
                    Eps_Vcu_Data.header.frame_id = "eps_link";
                    eps_data_pub->publish(Eps_Vcu_Data);
                }
            }
        }
        if (FD_ISSET(s3, &readfds))
        {
            ssize_t nbytes = read(s3, &frame, sizeof(struct can_frame));
            if (nbytes > 0) {
                if (selected_sensor_mode == "imu") {
                    if (parseChaokeImuFrame(frame, chaoke_imu_state, Chaoke_Imu_Data, Chaoke_Imu_Custom_Data)) {
                        auto now = node->now();
            
                        Chaoke_Imu_Data.header.stamp = now;
                        Chaoke_Imu_Data.header.frame_id = "imu_link";
            
                        Chaoke_Imu_Custom_Data.header.stamp = now;
                        Chaoke_Imu_Custom_Data.header.frame_id = "imu_link";
            
                        chaoke_imu_pub->publish(Chaoke_Imu_Data);
                        chaoke_imu_data_pub->publish(Chaoke_Imu_Custom_Data);
                    }
                } else {
                    parseInsFrame(frame, Ins_Data,
                                  flag_800, flag_801, flag_802, flag_805,
                                  flag_806, flag_807, flag_808, flag_809,
                                  flag_810, flag_811, flag_812, flag_813,
                                  flag_814);
                }
            }
        }
        if (FD_ISSET(s0, &readfds)) {
            ssize_t nbytes = read(s0, &frame, sizeof(struct can_frame));
            if (nbytes > 0) {
                if (frame.can_id == 0x208){
                    CanMessage208 parsed_msg_208 = parseCanMessage208(frame);
                    Mcu_Vcu_Data.rear_enable_status_208 = parsed_msg_208.enable_status;
                    Mcu_Vcu_Data.rear_direction_status_208 = parsed_msg_208.direction_status;
                    Mcu_Vcu_Data.rear_operation_mode_208 = parsed_msg_208.operation_mode;
                    Mcu_Vcu_Data.rear_heartbeat_208 = parsed_msg_208.heartbeat;
                    Mcu_Vcu_Data.rear_bus_voltage_208 = parsed_msg_208.bus_voltage;
                    Mcu_Vcu_Data.rear_actual_rpm =
                        static_cast<int16_t>(parsed_msg_208.actual_rpm / kRearMotorReductionRatio);
                    Mcu_Vcu_Data.rear_actual_torque_208 =
                        parsed_msg_208.actual_torque;
                    Mcu_Vcu_Data.rear_bus_current = parsed_msg_208.bus_current;

                    std_msgs::msg::Float64 rear_wheel_rpm_msg;
                    rear_wheel_rpm_msg.data =
                        static_cast<double>(parsed_msg_208.actual_rpm) /
                        kRearMotorReductionRatio;
                    rear_wheel_rpm_pub->publish(rear_wheel_rpm_msg);

                    Mcu_Vcu_Data.header.stamp = node->now();
                    Mcu_Vcu_Data.header.frame_id = "rear_mcu_link";
                    mcu_data_pub->publish(Mcu_Vcu_Data);
                }
                else if (frame.can_id == 0x209){
                    CanMessage209 parsed_msg_209 = parseCanMessage209(frame);
                    Mcu_Vcu_Data.rear_fault_code_209 = parsed_msg_209.fault_code;
                    Mcu_Vcu_Data.rear_motor_temp = parsed_msg_209.motor_temp;
                    Mcu_Vcu_Data.rear_controller_temp = parsed_msg_209.controller_temp;
                    Mcu_Vcu_Data.rear_heartbeat_209 = parsed_msg_209.heartbeat;

                    Mcu_Vcu_Data.header.stamp = node->now();
                    Mcu_Vcu_Data.header.frame_id = "rear_mcu_link";
                    mcu_data_pub->publish(Mcu_Vcu_Data);
                }
            }
        }
        

        // if(flag_174 && flag_178 && flag_17C){
        //     Imu_Data.header.stamp = node->now();
        //     Imu_Data.header.frame_id = "imu_link";
        //     imu_data_pub->publish(Imu_Data);

        //     // std::cout<< Imu_Data.message_counter_174 <<std::endl;
        //     // std::cout<< Imu_Data.message_counter_178 <<std::endl;
        //     // std::cout<< Imu_Data.message_counter_17c <<std::endl;
        //     //std::cout<<"nbytes:"<<111111111<<std::endl;

        //     flag_174 = false;
        //     flag_178 = false;
        //     flag_17C = false;
        // }

        const bool current_ins_packet_ready = flag_800 && flag_801 && flag_802 && flag_805;
        const bool full_ins_packet_ready = current_ins_packet_ready && flag_806 && flag_807
             && flag_808 && flag_809 && flag_810 && flag_811 && flag_812 && flag_813
             && flag_814;

        if(current_ins_packet_ready || full_ins_packet_ready){
        // if(true){
            Ins_Data.header.stamp = node->now();
            Ins_Data.header.frame_id = "ins_link";
            Ins_data_pub->publish(Ins_Data);

            //std::cout<<"nbytes:"<<33333333333<<std::endl;

            flag_800 = false;
            flag_801 = false;
            flag_802 = false;
            flag_805 = false;
            flag_806 = false;
            flag_807 = false;
            flag_808 = false;
            flag_809 = false;
            flag_810 = false;
            flag_811 = false;
            flag_812 = false;
            flag_813 = false;
            flag_814 = false;
        }
        rclcpp::spin_some(node);
        //loop_rate.sleep();
    }
    close(s0);
    close(s1);
    close(s2);
    close(s3);
    rclcpp::shutdown();
    return 0;
}
