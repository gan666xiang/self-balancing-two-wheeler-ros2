# Self-Balancing Two-Wheeled Vehicle Control System in ROS 2 (`self-balancing-two-wheeler-ros2`)

![Platform](https://img.shields.io/badge/Platform-NVIDIA%20Orin%20(Embedded%20Linux)-76b900)
![ROS2](https://img.shields.io/badge/ROS%202-Humble%20(C%2B%2B17)-blue)
![Bus](https://img.shields.io/badge/Bus-Linux%20SocketCAN%20(can0%2F1%2F2)-orange)
![Control](https://img.shields.io/badge/Control-ADRC%20(LESO)%20%7C%20LQR%20%7C%20Decoupled%20Roll%20MPC--ESO-purple)

基于 **NVIDIA Orin + Embedded Linux + ROS 2 + SocketCAN** 的低速自平衡两轮车抗扰控制系统。打通多通道物理 CAN 总线（IMU / 组合导航 / 轮毂驱动电机 / 前轮转向 EPS）、自定义 ROS 2 消息体系与 **100 Hz 周期性 C++ 闭环控制架构**，支持 **原地定车 ADRC（三阶线性扩张状态观测器 LESO）**、**LQR** 与 **解耦侧倾 MPC-ESO（Decoupled Roll MPC + ESO）** 多种控制算法，并配套实车实验与单元测试验证。

> 📖 详细嵌入式系统集成与 ADRC/LESO 实车复盘笔记：[docs/PROJECT_SUMMARY.md](docs/PROJECT_SUMMARY.md)

---

## 🎬 实车自平衡测试演示

### 1. 户外低速直线行驶自平衡测试

https://github.com/user-attachments/assets/43234c2f-a6f7-4be5-8a85-0185f6394ea3

### 2. 原地定车抗扰自平衡近景测试

https://github.com/user-attachments/assets/66fd769b-6c14-4281-949d-be20e97fe75e

---

## 系统闭环架构与 ROS 2 节点拓扑

```mermaid
flowchart LR
    subgraph HW["整车硬件与多路 SocketCAN 总线"]
        IMU["IMU / INS\n0x174/178/17C & 0x320~0x32E"]
        REAR["后轮驱动电机\nTx: 0x207 / Rx: 0x208, 0x209"]
        FRONT["前轮驱动电机\nTx: 0x203 / Rx: 0x204, 0x205"]
        EPS["前轮转向电机 (EPS)\nTx: 0x213 / Rx: 0x214"]
    end

    subgraph ROS2["NVIDIA Orin (Embedded Linux / ROS 2 C++17)"]
        RX["can_pkg (can_vcu_pub)\nSocketCAN 多路接收与协议解码"]
        INTENT["intent_recognition_node\n骑行意图识别与期望倾角滤波"]
        CTRL["balance_assist_controller (100Hz)\nADRC(LESO) / LQR / Decoupled Roll MPC-ESO\n纵向与侧向车速观测 (vy_estimator)"]
        TX["can_sender_pkg (can_sender)\n指令编码、限幅与 can0/1/2 下发"]
    end

    IMU -- "SocketCAN" --> RX
    REAR -- "反馈报文" --> RX
    FRONT -- "反馈报文" --> RX
    EPS -- "转向反馈" --> RX

    RX -- "/imu_data /ins_data\n/mcu/data /eps/data" --> CTRL
    RX --> INTENT
    INTENT -- "/angleroll_intent" --> CTRL
    CTRL -- "/motorcommands\n(转矩 / 转角 / 使能)" --> TX

    TX -- "can0: 0x207" --> REAR
    TX -- "can1: 0x203" --> FRONT
    TX -- "can2: 0x213" --> EPS
```

---

## 核心技术与工程亮点

### 1. 多通道 Linux SocketCAN 总线适配（`can_pkg` & `can_sender_pkg`）
- 基于原生 `PF_CAN` / `SOCK_RAW` / `CAN_RAW` 套接字实现多路物理 CAN（`can0`、`can1`、`can2`）收发与多线程解耦。
- 按整车通信协议完成位操作解包、字节序处理与物理量转换（`Physical = Raw × Factor + Offset`），覆盖后轮驱动（`0x207 ↔ 0x208/0x209`）、前轮驱动（`0x203 ↔ 0x204/0x205`）、前轮转向 EPS（`0x213 ↔ 0x214`）及 IMU/INS 姿态报文。
- 统一车体坐标系与姿态符号定义（$\theta = -\text{roll},\ p = -\omega_x,\ \psi = \text{yaw},\ r = \omega_z$），规避执行器正负方向反转导致的闭环发散。

### 2. 100 Hz 闭环多算法控制架构（`balance_assist_controller`）
- **原地定车 ADRC + 三阶 LESO（抗扰自平衡）**：
  - 针对非同轴两轮车近零速时传统侧偏模型（含 $1/v$ 项）数值奇异的问题，在固定前轮转向角约束下建立侧倾简化动力学 $\ddot{\theta} = b_0 F_{xr} + f_\theta$。
  - 设计三阶线性扩张状态观测器估计侧倾角、角速度及总扰动（模型误差 + 摩擦 + 挂物载荷 + 偏置），按车轮半径换算电机转矩 $T_r = F_{xr} R_w$ 并区分电机正/反转不对称名义增益（$b_{0+} = -0.65,\ b_{0-} = -0.50$）。
- **解耦侧倾 MPC-ESO（`decoupled_roll_mpc.cpp` / `controller_mpc_eso.cpp`）**：
  - 基于 Eigen 实现离散化滚动优化求解与状态扰动观测，支持通过 YAML 配置灵活切换控制策略与在线状态估计（`vehicle_vy_observer` / `vy_estimator`），并配套 C++ 单元测试与 Python 数值一致性验证脚本。
- **工程安全与数据闭环**：
  - 动态计算实际控制步长 `dt` 并设置异常保护默认值；输出力矩/转向角硬限幅；支持 ROS 2 Bag 同步录制状态量、扰动估计与执行器实际反馈用于波形复盘。

### 3. 实车抗扰验证指标（19 组实车记录）
在室内挂物扰动实车工况下对比 ADRC 与 LQR 的实测统计表现：

| 评价指标 | ADRC (LESO) | LQR |
| :--- | :---: | :---: |
| **侧倾角标准差** | **`0.417°`** | `0.442°` |
| **后轮实际转矩标准差** | **`10.680 N·m`** | `12.350 N·m` |
| **后轮实际转矩 RMS** | **`10.776 N·m`** | `12.552 N·m` |

ADRC 在三类工况（室内标称、室内挂物扰动、室外路面）下后轮转矩 `1.5~10 Hz` 高频能量占比控制在 `0.7%~0.8%`，展现出良好的抗载荷扰动与执行器平滑性。

---

## 工作区目录结构

```text
self-balancing-two-wheeler-ros2/
├── src/
│   ├── can_msgs/                       # 13个自定义 ROS 2 消息 (IMU/INS/EPS/MCU/Motorcommands/ADRC/MPC-ESO)
│   ├── can_pkg/                        # SocketCAN 接收驱动与整车传感器/执行器状态解码节点 (can_vcu_pub)
│   ├── can_sender_pkg/                 # 多通道 SocketCAN 指令编码与限幅下发节点 (can_sender)
│   ├── balance_assist_controller/      # 核心控制算法包 (100Hz C++17)
│   │   ├── include/balance_assist_controller/
│   │   │   ├── balance_controller.hpp
│   │   │   ├── decoupled_roll_mpc.hpp
│   │   │   └── intent_recognition_node.hpp
│   │   ├── src/
│   │   │   ├── balance_controller.cpp          # 主控制节点与回调状态管理
│   │   │   ├── controller_core.cpp             # ADRC / 基础控制核心逻辑
│   │   │   ├── controller_lqr_mpc.cpp          # LQR 与全耦合 MPC 求解
│   │   │   ├── controller_mpc_eso.cpp          # MPC + 扩张状态观测器 (ESO)
│   │   │   ├── decoupled_roll_mpc.cpp          # 解耦侧倾 MPC 求解器 (Eigen Cholesky)
│   │   │   ├── intent_recognition_node.cpp     # 意图识别与侧倾参考生成
│   │   │   ├── vehicle_vy_observer.cpp / vy_estimator.hpp  # 侧向/纵向速度估计
│   │   │   └── controller_pure_eps_bench.cpp   # EPS 转向台架单测模式
│   │   ├── config/                     # controller_params.yaml / mpc_config.yaml / logging 配置
│   │   ├── launch/                     # 控制器与 EPS 台架 launch 文件
│   │   ├── scripts/                    # EPS 阶跃测试与 ROS 2 Bag 录包脚本
│   │   └── test/                       # C++ (GTest) 与 Python MPC 数值验证单元测试
│   └── balance_assist_bringup/         # 整车多节点一键启动 launch 与脚本
└── docs/
    └── PROJECT_SUMMARY.md              # 详细 CAN 协议映射、ADRC/LESO 数学推导与实车复盘
```

---

## 构建与单元测试（ROS 2 Humble）

```bash
# 1. 编译工作区
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 2. 运行解耦侧倾 MPC 单元测试
source install/setup.bash
colcon test --packages-select balance_assist_controller
python3 src/balance_assist_controller/test/verify_decoupled_roll_mpc.py

# 3. 启动控制器（需先通过 ip link 配置 can0/can1/can2）
ros2 launch balance_assist_bringup balance_assist.launch.py
```
