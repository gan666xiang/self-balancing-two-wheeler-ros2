#!/bin/bash

# 简化ROS2日志输出脚本
# 去掉文件路径、行号等调试信息

# 设置简化的日志格式
export RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{name}]: {message}"

# 禁用彩色输出中的文件信息
export RCUTILS_COLORIZED_OUTPUT=0

# 设置日志级别
export RCUTILS_LOGGING_USE_STDOUT=1

# 创建日志目录
mkdir -p ~/balanceassist/balanceassist_logs

# 启动控制器节点，同时输出到终端和文件
echo "启动平衡控制器，日志已简化..."
echo "日志文件保存位置: ~/balanceassist/balanceassist_logs/"

# 使用tee命令同时输出到终端和文件
ros2 run balance_assist_controller balance_controller_node 2>&1 | tee ~/balanceassist/balanceassist_logs/balance_controller_$(date +%Y%m%d_%H%M%S).log

# 或者只在终端显示简化日志，完整日志保存到文件
# ros2 run balance_assist_controller balance_controller_node > ~/balanceassist_logs/balance_controller_$(date +%Y%m%d_%H%M%S).log 2>&1 &
# tail -f ~/balanceassist_logs/balance_controller_$(date +%Y%m%d_%H%M%S).log | sed 's/\[[^]]*balance_controller\.cpp:[0-9]*\]//g'
