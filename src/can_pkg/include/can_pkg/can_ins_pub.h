#include <linux/can.h>
#include <linux/can/raw.h>
#include <rclcpp/rclcpp.hpp>
#include <cstring>
#include <can_msgs/msg/imudata.hpp>
#include <can_msgs/msg/insdata.hpp>
#include <linux/can.h>
#include <cstdint>

struct CanMessage800
{
   uint16_t WeekTime;
   uint32_t GpsTime;
};

struct CanMessage801
{
   double AngRateRawX;
   double AngRateRawY;
   double AngRateRawZ;
};

struct CanMessage802
{
   double AccelRawX;
   double AccelRawY;
   double AccelRawZ;
};

struct CanMessage805
{
   double PosAlt;
};

struct CanMessage806
{
   double PosESigma;
   double PosNSigma;
   double PosUSigma;
};

struct CanMessage807
{
   double VelE;
   double VelN;
   double VelU;
   double Vel;
};

struct CanMessage808
{
   double VelESigma;
   double VelNSigma;
   double VelUSigma;
   double VelSigma;
};

struct CanMessage809
{
   double AccelX;
   double AccelY;
   double AccelZ;
};

struct CanMessage810
{
   double AngleHeading;
   double AnglePitch;
   double AngleRoll;
};

struct CanMessage811
{
   double AngleHeadingSigma;
   double AnglePitchSigma;
   double AngleRollSigma;
};

struct CanMessage812
{
   double AngRateX;
   double AngRateY;
   double AngRateZ;
};
struct CanMessage813
{
   double PosLon;
};
struct CanMessage814
{
   double PosLat;
};
// struct Ins_DATA
// {  //800
//    uint16_t WeekTime;
//    uint32_t GpsTime;
//    //801
//    double AngRateRawX;
//    double AngRateRawY;
//    double AngRateRawZ;
//    //802
//    double AccelRawX;
//    double AccelRawY;
//    double AccelRawZ;
//    //805
//    double PosAlt;
//    //806
//    double PosESigma;
//    double PosNSigma;
//    double PosUSigma;
//    //807
//    double VelE;
//    double VelN;
//    double VelU;
//    double Vel;
//    //808
//    double VelESigma;
//    double VelNSigma;
//    double VelUSigma;
//    double VelSigma;
//    //809
//    double AccelX;
//    double AccelY;
//    double AccelZ;
//    //810
//    double AngleHeading;
//    double AnglePitch;
//    double AngleRoll;
//    //811
//    double AngleHeadingSigma;
//    double AnglePitchSigma;
//    double AngleRollSigma;
//    //812
//    double AngRateX;
//    double AngRateY;
//    double AngRateZ;
// }

    //can报文处理
    CanMessage800 parseCanMessage800(const struct can_frame &frame);
    CanMessage801 parseCanMessage801(const struct can_frame &frame);
    CanMessage802 parseCanMessage802(const struct can_frame &frame);
    CanMessage805 parseCanMessage805(const struct can_frame &frame);
    CanMessage806 parseCanMessage806(const struct can_frame &frame);
    CanMessage807 parseCanMessage807(const struct can_frame &frame);
    CanMessage808 parseCanMessage808(const struct can_frame &frame);
    CanMessage809 parseCanMessage809(const struct can_frame &frame);
    CanMessage810 parseCanMessage810(const struct can_frame &frame);
    CanMessage811 parseCanMessage811(const struct can_frame &frame);
    CanMessage812 parseCanMessage812(const struct can_frame &frame);
    CanMessage813 parseCanMessage813(const struct can_frame &frame);
    CanMessage814 parseCanMessage814(const struct can_frame &frame);
