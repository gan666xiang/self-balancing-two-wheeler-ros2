// can_sender.cpp
// 功能：订阅 ROS 2 话题 /motorcommands，将 Motorcommands 消息转换为符合协议的 CAN 帧
//       发送至 can0 接口（支持 0x207 后轮电机）、can1 接口（支持 0x203 主电机）
//       和 can2 接口（支持 0x213 辅助电机控制）

#include <rclcpp/rclcpp.hpp>                              // ROS 2 核心库
#include <can_msgs/msg/motorcommands.hpp> // 自定义消息类型
#include <thread>                                         // 多线程支持
#include <chrono>                                         // 时间控制（sleep）
#include <cstring>                                        // C 字符串操作（strcpy）
#include <linux/can.h>                                   // CAN 协议结构体（struct can_frame）
#include <linux/can/raw.h>                               // CAN_RAW 套接字类型
#include <sys/socket.h>                                  // socket() 系统调用
#include <sys/ioctl.h>                                   // ioctl() 用于获取接口索引
#include <net/if.h>                                      // ifreq 结构体
#include <unistd.h>                                      // close() 系统调用
#include <mutex>                                         // 互斥锁，用于线程安全
#include <string>

// 使用命名空间简化代码
using namespace std::chrono_literals;

namespace
{
constexpr double kFrontMotorReductionRatio = 10.0;
constexpr uint8_t kTorqueControlMode = 2;
constexpr uint8_t kAngleControlMode = 1;
// 在此修改CAN接口
constexpr char kRearCanInterface[] = "can0";
constexpr char kFrontCanInterface[] = "can1";
constexpr char kEpsCanInterface[] = "can2";
}  // namespace

class CanSenderNode : public rclcpp::Node
{
public:
    /**
     * 构造函数：初始化节点、CAN 套接字、订阅者和发送线程
     */
    CanSenderNode() : Node("can_sender_node"), latest_cmd_valid_(false)
    {
        command_timeout_sec_ = this->declare_parameter<double>(
            "command_timeout_sec", 0.1);

        // 初始化 CAN 套接字（底层与硬件通信）
        if (!initCanSockets()) {
            RCLCPP_FATAL(this->get_logger(), "Failed to initialize CAN sockets");
            return;
        }

        // 创建订阅者，监听 /motorcommands 话题
        // 当收到 Motorcommands 消息时，回调函数会更新 latest_cmd_
        sub_ = this->create_subscription<can_msgs::msg::Motorcommands>(
            "/motorcommands",     // 话题名称
            10,                          // 队列长度
            [this](const can_msgs::msg::Motorcommands::SharedPtr msg) {
                // 使用互斥锁保护共享数据
                std::lock_guard<std::mutex> lock(cmd_mutex_);
                latest_cmd_ = *msg;                    // 保存最新命令
                latest_cmd_time_ = std::chrono::steady_clock::now();
                latest_cmd_valid_ = true;              // 标记命令有效
                RCLCPP_DEBUG(this->get_logger(), "Received motor command: motor203_enable=%d, rpm=%d",
                             msg->rw_motor_enable, msg->rw_motor_target_rpm);
            });

        // 启动独立线程用于周期性发送 CAN 帧
        // 避免阻塞 ROS 的 spin() 主循环
        send_thread_ = std::thread(&CanSenderNode::sendLoop, this);
        initialized_ = true;

        RCLCPP_INFO(this->get_logger(), "CAN Sender Node started, subscribing to /motorcommands.");
    }

    bool isInitialized() const
    {
        return initialized_;
    }

    /**
     * 析构函数：清理资源，确保线程和套接字正确关闭
     */
    ~CanSenderNode()
    {
        // 等待发送线程结束
        if (send_thread_.joinable()) {
            send_thread_.join();
        }

        // 关闭 CAN 套接字
        if (front_can_socket_ != -1) {
            close(front_can_socket_);
            RCLCPP_INFO(this->get_logger(), "Front drive CAN socket closed.");
        }

        if (eps_can_socket_ != -1) {
            close(eps_can_socket_);
            RCLCPP_INFO(this->get_logger(), "EPS CAN socket closed.");
        }

        if (rear_can_socket_ != -1) {
            close(rear_can_socket_);
            RCLCPP_INFO(this->get_logger(), "Rear CAN socket closed.");
        }
    }

private:
    bool bindCanSocket(const std::string &interface_name, int &socket_fd)
    {
        socket_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (socket_fd == -1) {
            RCLCPP_ERROR(this->get_logger(), "Error: Failed to create CAN socket for %s. errno=%d: %s",
                         interface_name.c_str(), errno, strerror(errno));
            return false;
        }

        struct ifreq ifr;
        strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
        ifr.ifr_name[IFNAMSIZ - 1] = '\0';

        if (ioctl(socket_fd, SIOCGIFINDEX, &ifr) == -1) {
            RCLCPP_ERROR(this->get_logger(), "Error: CAN interface '%s' does not exist. errno=%d: %s",
                         interface_name.c_str(), errno, strerror(errno));
            close(socket_fd);
            socket_fd = -1;
            return false;
        }

        struct sockaddr_can addr;
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (bind(socket_fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == -1) {
            RCLCPP_ERROR(this->get_logger(), "Error: Failed to bind CAN socket to %s. errno=%d: %s",
                         interface_name.c_str(), errno, strerror(errno));
            close(socket_fd);
            socket_fd = -1;
            return false;
        }

        return true;
    }

    /** 初始化源码中固定接口对应的 CAN 套接字。 */
    bool initCanSockets()
    {
        if (!bindCanSocket(rear_can_interface_, rear_can_socket_)) {
            return false;
        }
        if (!bindCanSocket(front_can_interface_, front_can_socket_)) {
            close(rear_can_socket_);
            rear_can_socket_ = -1;
            return false;
        }
        if (!bindCanSocket(eps_can_interface_, eps_can_socket_)) {
            close(rear_can_socket_);
            close(front_can_socket_);
            rear_can_socket_ = -1;
            front_can_socket_ = -1;
            return false;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "CAN sockets initialized: rear=%s, front=%s, eps=%s",
            rear_can_interface_.c_str(), front_can_interface_.c_str(),
            eps_can_interface_.c_str());
        return true;
    }

    /**
     * 发送循环：周期性构造并发送 0x203 和 0x213 CAN 帧
     * 运行在独立线程中，频率 100Hz（10ms 间隔）
     */
    void sendLoop()
    {
        // === 初始化 0x203 CAN 帧（主电机控制）===
        struct can_frame frame_203;
        frame_203.can_id = 0x203;             // CAN 标识符：0x203
        frame_203.can_dlc = 8;                // 数据长度：8 字节
        std::memset(frame_203.data, 0, 8);    // 初始化数据为 0

        // === 初始化 0x213 CAN 帧（辅助电机控制）===
        struct can_frame frame_213;
        frame_213.can_id = 0x213;             // CAN 标识符：0x213
        frame_213.can_dlc = 8;                // 数据长度：8 字节
        std::memset(frame_213.data, 0, 8);    // 初始化数据为 0

        // === 初始化 0x207 CAN 帧（后轮电机控制）===
        struct can_frame frame_207;
        frame_207.can_id = 0x207;
        frame_207.can_dlc = 8;
        std::memset(frame_207.data, 0, 8);

        // 心跳计数器（0~15 循环），用于监控通信活跃性
        uint8_t heartbeat_203 = 0;
        uint8_t heartbeat_213 = 0;
        uint8_t heartbeat_207 = 0;

        // 主循环：持续发送 CAN 帧
        while (rclcpp::ok()) {
            // ==== 构造 0x203 帧 ====
            {
                // 使用互斥锁保护对 latest_cmd_ 的读取
                std::lock_guard<std::mutex> lock(cmd_mutex_);

                // 判断是否有有效命令
                const bool command_fresh = latest_cmd_valid_ &&
                    std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - latest_cmd_time_).count() <=
                        command_timeout_sec_;
                if (command_fresh) {
                    // --- 字节 0：控制标志位（位操作打包）---
                    uint8_t byte0 = 0;
                    byte0 |= (latest_cmd_.rw_motor_enable ? 1 : 0) << 0;       // Bit 0: 电机使能
                    // 转矩正负决定正反转，方向位保持0。
                    byte0 |= (kTorqueControlMode & 0x03) << 2;
                    byte0 |= (heartbeat_203 & 0x0F) << 4;                       // Bit 4-7: 心跳信号（4位，覆盖 bit4）
                    frame_203.data[0] = byte0;

                    // --- 字节 1-2：目标转速（RPM）---
                    // 协议：分辨率 0.1 rpm，偏移量 0 → 值 = 原始值 × 10
                    const double motor_target_rpm = 0.0;
                    int16_t rpm_scaled = static_cast<int16_t>(motor_target_rpm * 10.0 + 16000.0);
                    frame_203.data[1] = (rpm_scaled >> 8) & 0xFF;  // 低字节（LSB）
                    frame_203.data[2] = (rpm_scaled >> 0) & 0xFF;  // 高字节（MSB），小端序

                    // --- 字节 3-4：目标扭矩（N·m）---
                    // 协议：分辨率 0.1 Nm → 值 = 原始值 × 10
                    const double motor_target_torque =
                        latest_cmd_.rw_motor_target_torque / kFrontMotorReductionRatio;
                    int16_t torque_scaled = static_cast<int16_t>(motor_target_torque * 10.0 + 30000.0);
                    frame_203.data[3] = (torque_scaled >> 8) & 0xFF;  // LSB
                    frame_203.data[4] = (torque_scaled >> 0) & 0xFF;  // MSB

                    // --- 字节 5-7：保留位 ---
                    // 协议中未使用，保持为 0（已由 memset 初始化）
                } else {
                    frame_203.data[0] =
                        ((kTorqueControlMode & 0x03) << 2) |
                        ((heartbeat_203 & 0x0F) << 4);
                    const int16_t zero_rpm = 16000;
                    const int16_t zero_torque = 30000;
                    frame_203.data[1] = (zero_rpm >> 8) & 0xFF;
                    frame_203.data[2] = zero_rpm & 0xFF;
                    frame_203.data[3] = (zero_torque >> 8) & 0xFF;
                    frame_203.data[4] = zero_torque & 0xFF;
                    std::memset(&frame_203.data[5], 0, 3);
                }
            }

            // ==== 构造 0x213 帧 ====
            {
                std::lock_guard<std::mutex> lock(cmd_mutex_);

                const bool command_fresh = latest_cmd_valid_ &&
                    std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - latest_cmd_time_).count() <=
                        command_timeout_sec_;
                if (command_fresh) {
                    // --- 字节 0：使能 + 控制模式 + 心跳 ---
                    frame_213.data[0] = 0;
                    frame_213.data[0] |= (latest_cmd_.eps_motor_enable ? 1 : 0) << 0;           // Bit 0: 使能
                    frame_213.data[0] |= (kAngleControlMode & 0x0F) << 2;
                    frame_213.data[0] |= (heartbeat_213 & 0x0F) << 4;                           // Bit 4-7: 心跳

                    // --- 字节 1-2：目标扭矩（N·m）---
                    int16_t torque_scaled = static_cast<int16_t>(30000);
                    frame_213.data[1] = (torque_scaled >> 8) & 0xFF;  // LSB
                    frame_213.data[2] = (torque_scaled >> 0) & 0xFF;  // MSB

                    // --- 字节 3-4：目标角度（度）---
                    // 协议：分辨率 0.1 deg → 值 = 原始值 × 10
                    int16_t angle_scaled = static_cast<int16_t>(latest_cmd_.eps_motor_target_angle * 100.0 + 30000.0) ;
                    frame_213.data[3] = (angle_scaled >> 8) & 0xFF;  // LSB
                    frame_213.data[4] = (angle_scaled >> 0) & 0xFF;  // MSB

                    frame_213.data[5] = 0x4B;
                    frame_213.data[6] = 0x00;
                    frame_213.data[7] = 0x00;

                    // --- 字节 5-7：保留 ---
                    // 保持为 0
                } else {
                    frame_213.data[0] =
                        ((kAngleControlMode & 0x0F) << 2) |
                        ((heartbeat_213 & 0x0F) << 4);
                    const int16_t zero_command = 30000;
                    frame_213.data[1] = (zero_command >> 8) & 0xFF;
                    frame_213.data[2] = zero_command & 0xFF;
                    frame_213.data[3] = (zero_command >> 8) & 0xFF;
                    frame_213.data[4] = zero_command & 0xFF;
                    frame_213.data[5] = 0x4B;
                    frame_213.data[6] = 0;
                    frame_213.data[7] = 0;
                }
            }

            // ==== 构造 0x207 帧 ====
            {
                std::lock_guard<std::mutex> lock(cmd_mutex_);

                const bool command_fresh = latest_cmd_valid_ &&
                    std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - latest_cmd_time_).count() <=
                        command_timeout_sec_;
                if (command_fresh) {
                    uint8_t byte0 = 0;
                    byte0 |= (latest_cmd_.rear_motor_enable ? 1 : 0) << 0;
                    // 转矩正负决定正反转，方向位保持0。
                    byte0 |= (kTorqueControlMode & 0x03) << 2;
                    byte0 |= (heartbeat_207 & 0x0F) << 4;
                    frame_207.data[0] = byte0;

                    const double motor_target_rpm = 0.0;
                    int16_t rpm_scaled = static_cast<int16_t>(motor_target_rpm + 16000);
                    frame_207.data[1] = (rpm_scaled >> 8) & 0xFF;
                    frame_207.data[2] = rpm_scaled & 0xFF;

                    const double motor_target_torque = latest_cmd_.rear_motor_target_torque;
                    int16_t torque_scaled = static_cast<int16_t>((motor_target_torque + 3000.0) * 10.0);
                    frame_207.data[3] = (torque_scaled >> 8) & 0xFF;
                    frame_207.data[4] = torque_scaled & 0xFF;
                    std::memset(&frame_207.data[5], 0, 3);
                } else {
                    frame_207.data[0] =
                        ((kTorqueControlMode & 0x03) << 2) |
                        ((heartbeat_207 & 0x0F) << 4);
                    const int16_t zero_rpm = 16000;
                    const int16_t zero_torque = 30000;
                    frame_207.data[1] = (zero_rpm >> 8) & 0xFF;
                    frame_207.data[2] = zero_rpm & 0xFF;
                    frame_207.data[3] = (zero_torque >> 8) & 0xFF;
                    frame_207.data[4] = zero_torque & 0xFF;
                    std::memset(&frame_207.data[5], 0, 3);
                }
            }

            // ==== 发送 CAN 帧 ====
            // 发送 0x207 帧到 can0
            if (::write(rear_can_socket_, &frame_207, sizeof(frame_207)) != sizeof(frame_207)) {
                RCLCPP_WARN(this->get_logger(), "Failed to send CAN frame ID 0x207 on %s: errno=%d (%s)", rear_can_interface_.c_str(), errno, strerror(errno));
            } else {
                int rpm_sent = static_cast<int>(
                    static_cast<int16_t>((frame_207.data[1] << 8) | frame_207.data[2]) - 16000);
                int16_t torque_scaled = (static_cast<int16_t>(frame_207.data[3]) << 8) | frame_207.data[4];
                float torque_sent = (torque_scaled / 10.0f) - 3000.0f;

                RCLCPP_DEBUG(this->get_logger(), "Sent CAN 0x207 on %s: Enable=%d, MotorRPM=%d, MotorTorque=%.1f", rear_can_interface_.c_str(),
                             frame_207.data[0] & 0x01, rpm_sent, torque_sent);
            }

            // 发送 0x203 帧到 can1
            if (::write(front_can_socket_, &frame_203, sizeof(frame_203)) != sizeof(frame_203)) {
                RCLCPP_WARN(this->get_logger(), "Failed to send CAN frame ID 0x203 on %s: errno=%d (%s)", front_can_interface_.c_str(), errno, strerror(errno));
            } else {
                // 日志：解析发送的数据用于调试
                int rpm_sent = static_cast<int>(
                    ((static_cast<int16_t>((frame_203.data[1] << 8) | frame_203.data[2])) - 16000) /
                    10.0 / kFrontMotorReductionRatio);

                int16_t torque_scaled = (static_cast<int16_t>(frame_203.data[3]) << 8) | frame_203.data[4];
                float torque_sent = ((torque_scaled - 30000.0) / 10.0) *
                                    kFrontMotorReductionRatio;

                RCLCPP_DEBUG(this->get_logger(), "Sent CAN 0x203 on %s: Enable=%d, WheelRPM=%d, WheelTorque=%.1f", front_can_interface_.c_str(),
                             frame_203.data[0] & 0x01, rpm_sent, torque_sent);
            }

            // 发送 0x213 帧到 can2
            if (::write(eps_can_socket_, &frame_213, sizeof(frame_213)) != sizeof(frame_213)) {
                RCLCPP_WARN(this->get_logger(), "Failed to send CAN frame ID 0x213 on %s: errno=%d (%s)", eps_can_interface_.c_str(), errno, strerror(errno));
            } else {
                int16_t torque213_scaled = (static_cast<int16_t>(frame_213.data[1]) << 8) | frame_213.data[2];
                float torque_sent = (torque213_scaled - 30000.0) / 10.0;
                float angle_sent = (static_cast<int16_t>((frame_213.data[3] << 8) | frame_213.data[4])) / 10.0;
                RCLCPP_DEBUG(this->get_logger(), "Sent CAN 0x213 on %s: Enable=%d, Torque=%.1f, Angle=%.1f", eps_can_interface_.c_str(),
                             frame_213.data[0] & 0x01, torque_sent, angle_sent);
            }

            // ==== 更新心跳信号（0~15 循环）====
            heartbeat_203 = (heartbeat_203 + 1) & 0x0F;  // 等效于 % 16
            heartbeat_213 = (heartbeat_213 + 1) & 0x0F;
            heartbeat_207 = (heartbeat_207 + 1) & 0x0F;

            // 控制发送频率：10ms → 100Hz
            std::this_thread::sleep_for(std::chrono::milliseconds(10));//发送频率
        }
    }

private:
    bool initialized_ = false;
    std::string rear_can_interface_ = kRearCanInterface;
    std::string front_can_interface_ = kFrontCanInterface;
    std::string eps_can_interface_ = kEpsCanInterface;
    double command_timeout_sec_ = 0.1;
    int rear_can_socket_ = -1;   // 后轮电机控制 (can0)
    int front_can_socket_ = -1;  // 主电机控制 (can1)
    int eps_can_socket_ = -1;    // EPS控制 (can2)
    std::thread send_thread_;  // 发送线程

    // 订阅者：接收来自上层控制器的命令
    rclcpp::Subscription<can_msgs::msg::Motorcommands>::SharedPtr sub_;

    // 共享数据：被回调和 sendLoop 线程访问
    can_msgs::msg::Motorcommands latest_cmd_;  // 最新命令
    bool latest_cmd_valid_;  // 标记是否有有效命令
    std::chrono::steady_clock::time_point latest_cmd_time_{};
    std::mutex cmd_mutex_;   // 互斥锁，保护共享数据访问
};

/**
 * 主函数：初始化 ROS 2，创建节点，进入事件循环
 */
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);  // 初始化 ROS 2
    auto node = std::make_shared<CanSenderNode>();
    if (!node->isInitialized()) {
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::spin(node);  // 启动节点并处理回调
    rclcpp::shutdown();  // 清理
    return 0;
}
