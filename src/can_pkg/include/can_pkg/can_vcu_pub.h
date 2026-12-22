#include <linux/can.h>
#include <linux/can/raw.h>
#include <rclcpp/rclcpp.hpp>
#include <cstring>
#include <can_msgs/msg/imudata.hpp>
#include <can_msgs/msg/insdata.hpp>
#include <can_msgs/msg/epsvcu.hpp>
#include <can_msgs/msg/mcuvcu.hpp>
#include <linux/can.h>
#include <cstdint>

struct CanMessage204
{
   int enable_status;       
   int direction_status;    
   int operation_mode;      
   int heartbeat;            
   double bus_voltage;          
   int16_t actual_rpm;          
   double actual_torque;     
   double bus_current;
};
struct CanMessage205
{
    uint8_t fault_code;           
    int16_t motor_temp;          
    int16_t controller_temp;
    int heartbeat;
};
struct CanMessage208
{
   int enable_status;
   int direction_status;
   int operation_mode;
   int heartbeat;
   double bus_voltage;
   int16_t actual_rpm;
   double actual_torque;
   double bus_current;
};
struct CanMessage209
{
    uint8_t fault_code;
    int16_t motor_temp;
    int16_t controller_temp;
    int heartbeat;
};
// struct CanMessage174
// {
//     double yaw_rate;                       
//     int yaw_rate_status;                  
//     int cluster_status;                    
//     int16_t temperature;                        
//     double lateral_accel;                   
//     int lateral_accel_status;             
//     int message_counter;                  
//     int crc_check;            
// };
// struct CanMessage178
// {
//    double roll_rate;                      
//    int roll_rate_status;                   
//    int cluster_status;                 
//    int diagnostic_byte;                    
//    double longitudinal_accel;              
//    int longitudinal_accel_status;           
//    int message_counter;                
//    int crc_check;         
// };
// struct CanMessage17C
// {
//    double pitch_rate;                     
//    int pitch_rate_status;                  
//    int hardware;                                             
//    double vertical_accel;                   
//    int vertical_accel_status;              
//    int message_counter;                
//    int crc_check;       
// };
struct CanMessage214
{
    int enable_status;     
    int operation_mode;    
    int heartbeat;      
    double bus_voltage;     
    double actual_torque;  
    double actual_angle;    
    uint8_t fault_code;            
};
struct CanMessage {
    uint32_t can_id;
    uint8_t can_dlc;
    uint8_t data[8];
};
// struct MCU_EPS_DATA{
//    //204,205,214的电机数据
//    int MCU_enable_status;       
//    int direction_status;    
//    int MCU_operation_mode;      
//    int heartbeat_204;            
//    double MCU_bus_voltage;          
//    double actual_rpm;          
//    double MCU_actual_torque;     
//    double bus_current;

//    uint MCU_fault_code;           
//    int16_t motor_temp;          
//    int16_t controller_temp;
//    int heartbeat_205;

//    int EPS_enable_status;     
//    int EPS_operation_mode;    
//    int heartbeat_214;      
//    double EPS_bus_voltage;     
//    double EPS_actual_torque;  
//    double actual_angle;    
//    uint8_t EPS_fault_code;  
// } 
// struct IMU_DATA{
//     //174,178,17C的IMU数据
//     double yaw_rate;                       
//     int yaw_rate_status;                  
//     int cluster_status_174;                    
//     int16_t temperature;                        
//     double lateral_accel;                   
//     int lateral_accel_status;             
//     int message_counter_174;                  
//     int crc_check_174;

//     double roll_rate;                      
//     int roll_rate_status;                   
//     int cluster_status_174;                 
//     int diagnostic_byte;                    
//     double longitudinal_accel;              
//     int longitudinal_accel_status;           
//     int message_counter_178;                
//     int crc_check_178; 

//     double pitch_rate;                     
//     int pitch_rate_status;                  
//     int hardware;                                             
//     double vertical_accel;                   
//     int vertical_accel_status;              
//     int message_counter_17C;                
//     int crc_check_17C; 
// }
    // can_msgs::msgs::ImuData Imu_Data;
    // can_msgs::msgs::InsData Ins_Data;
    // can_msgs::msgs::Mcu_Vcu Mcu_Vcu_Data;
// void Imu_Data_initial (can_msgs::msg::Imudata Imu_Data)
// {
//     Imu_Data.yaw_rate = 0;
//     Imu_Data.yaw_rate_status = 0;
//     Imu_Data.cluster_status_174 = 0;
//     Imu_Data.temperature = 0;
//     Imu_Data.lateral_accel = 0;
//     Imu_Data.lateral_accel_status = 0;
//     Imu_Data.message_counter_174 = 0;
//     Imu_Data.crc_check_174 = 0;

//     Imu_Data.roll_rate = 0;
//     Imu_Data.roll_rate_status = 0;
//     Imu_Data.cluster_status_178 = 0;
//     Imu_Data.diagnostic_byte = 0;
//     Imu_Data.longitudinal_accel = 0;
//     Imu_Data.longitudinal_accel_status = 0;
//     Imu_Data.message_counter_178 = 0;
//     Imu_Data.crc_check_178 = 0;

//     Imu_Data.pitch_rate = 0;
//     Imu_Data.pitch_rate_status = 0;
//     Imu_Data.hardware = 0;
//     Imu_Data.vertical_accel = 0;
//     Imu_Data.vertical_accel_status = 0;
//     Imu_Data.message_counter_17c = 0;
//     Imu_Data.crc_check_17c = 0;

// }
void Eps_Vcu_Data_initial(can_msgs::msg::Epsvcu &eps_data)
{
    eps_data.eps_enable = 0;
    eps_data.eps_actual_mode = 0;
    eps_data.eps_heartbeat = 0;
    eps_data.eps_vbus_voltage = 0;
    eps_data.eps_actual_torque = 0x7530;
    eps_data.eps_actual_angle = 0x7530;
    eps_data.eps_fault_code = 0;
}

void Mcu_Vcu_Data_initial(can_msgs::msg::Mcuvcu &mcu_data)
{
    mcu_data.rwm_enable_status = 0;
    mcu_data.rwm_direction_status = 0;
    mcu_data.rwm_operation_mode = 0;
    mcu_data.rwm_heartbeat = 0;
    mcu_data.rwm_bus_voltage = 0;
    mcu_data.rwm_actual_rpm = 0;
    mcu_data.rwm_actual_torque = 0.0;
    mcu_data.rwm_bus_current = 0x7530;

    mcu_data.rwm_fault_code = 0;
    mcu_data.rwm_motor_temp = 0x41;
    mcu_data.rwm_controller_temp = 0x41;
    mcu_data.rwm_2_heartbeat = 0;

    mcu_data.rear_enable_status_208 = 0;
    mcu_data.rear_direction_status_208 = 0;
    mcu_data.rear_operation_mode_208 = 0;
    mcu_data.rear_heartbeat_208 = 0;
    mcu_data.rear_bus_voltage_208 = 0;
    mcu_data.rear_actual_rpm = 0;
    mcu_data.rear_actual_torque_208 = 0;
    mcu_data.rear_bus_current = 0;

    mcu_data.rear_fault_code_209 = 0;
    mcu_data.rear_motor_temp = 0;
    mcu_data.rear_controller_temp = 0;
    mcu_data.rear_heartbeat_209 = 0;
}
void Ins_Data_initial (can_msgs::msg::Insdata &Ins_Data)
{
    Ins_Data.weektime = 0;
    Ins_Data.gpstime = 0;

    Ins_Data.angraterawx = 0;
    Ins_Data.angraterawy = 0;
    Ins_Data.angraterawz = 0;

    Ins_Data.accelrawx = 0;
    Ins_Data.accelrawy = 0;
    Ins_Data.accelrawz = 0;

    Ins_Data.posalt = 0;

    Ins_Data.posesigma = 0;
    Ins_Data.posnsigma = 0;
    Ins_Data.posusigma = 0;

    Ins_Data.vele = 0;
    Ins_Data.veln = 0;
    Ins_Data.velu = 0;
    Ins_Data.vel = 0;

    Ins_Data.velesigma = 0;
    Ins_Data.velnsigma = 0;
    Ins_Data.velusigma = 0;
    Ins_Data.velsigma = 0;

    Ins_Data.accelx = 0;
    Ins_Data.accely = 0;
    Ins_Data.accelz = 0;
    
    Ins_Data.angleheading = 0;
    Ins_Data.anglepitch = 0;
    Ins_Data.angleroll = 0;

    Ins_Data.angleheadingsigma = 0;
    Ins_Data.anglepitchsigma = 0;
    Ins_Data.anglerollsigma = 0;

    Ins_Data.angratex = 0;
    Ins_Data.angratey = 0;
    Ins_Data.angratez = 0;

}
    //can报文处理
    CanMessage204 parseCanMessage204(const struct can_frame &frame);
    CanMessage205 parseCanMessage205(const struct can_frame &frame);
    // CanMessage174 parseCanMessage174(const struct can_frame &frame);
    // CanMessage178 parseCanMessage178(const struct can_frame &frame);
    // CanMessage17C parseCanMessage17C(const struct can_frame &frame);
    CanMessage214 parseCanMessage214(const struct can_frame &frame);
    

