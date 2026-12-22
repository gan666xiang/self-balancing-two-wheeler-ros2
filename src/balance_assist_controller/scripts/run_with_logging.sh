#!/bin/bash

# balance_assist_controller 带日志运行脚本
# 使用方法: ./run_with_logging.sh [log_level] [enable_file_log]

# 设置脚本参数
LOG_LEVEL=${1:-info}           # 默认日志级别为info
ENABLE_FILE_LOG=${2:-true}     # 默认启用文件日志
ENABLE_CONSOLE_LOG=${3:-true}  # 默认启用控制台日志

# 创建日志目录
LOG_DIR="$HOME/balanceassist_logs"
mkdir -p "$LOG_DIR"

# 生成时间戳
TIMESTAMP=$(date +"%Y%m%d_%H%M%S")
LOG_FILE="$LOG_DIR/balance_controller_$TIMESTAMP.log"

# 设置ROS2日志环境变量
export RCUTILS_LOGGING_USE_STDOUT=1              # 使用stdout输出
export RCUTILS_LOGGING_BUFFERED_STREAM=1         # 启用缓冲流
export RCUTILS_COLORIZED_OUTPUT=1                # 启用彩色输出
export RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{name}] {message} ({file_name}:{line_number})"

# 如果启用文件日志，设置相应环境变量
if [ "$ENABLE_FILE_LOG" = "true" ]; then
    export RCUTILS_LOGGING_OUTPUT_FORMAT="[{time}] [{severity}] [{name}] {message} ({file_name}:{line_number} in {function_name})"
fi

echo "========================================"
echo "启动平衡控制器 - 日志配置"
echo "========================================"
echo "日志级别: $LOG_LEVEL"
echo "控制台日志: $ENABLE_CONSOLE_LOG"
echo "文件日志: $ENABLE_FILE_LOG"
if [ "$ENABLE_FILE_LOG" = "true" ]; then
    echo "日志文件: $LOG_FILE"
fi
echo "========================================"

# 创建临时的ROS2日志配置文件
TEMP_LOG_CONFIG="/tmp/balance_controller_log_config.conf"
cat > "$TEMP_LOG_CONFIG" << EOF
# ROS2日志配置
# 生成时间: $(date)

# 日志级别设置
logger.balance_controller.level=$LOG_LEVEL

# 输出设置
console.enable=$ENABLE_CONSOLE_LOG
file.enable=$ENABLE_FILE_LOG
file.path=$LOG_FILE
EOF

# 构建运行命令
RUN_CMD="ros2 run balance_assist_controller balance_controller_node"

# 添加日志相关参数
RUN_CMD="$RUN_CMD --ros-args"
RUN_CMD="$RUN_CMD --log-level $LOG_LEVEL"
RUN_CMD="$RUN_CMD --enable-stdout-logs"

# 如果启用文件日志，使用tee命令同时输出到文件和终端
if [ "$ENABLE_FILE_LOG" = "true" ] && [ "$ENABLE_CONSOLE_LOG" = "true" ]; then
    echo "使用tee同时输出到终端和日志文件..."
    $RUN_CMD 2>&1 | tee "$LOG_FILE"
elif [ "$ENABLE_FILE_LOG" = "true" ] && [ "$ENABLE_CONSOLE_LOG" = "false" ]; then
    echo "仅输出到日志文件..."
    $RUN_CMD > "$LOG_FILE" 2>&1
elif [ "$ENABLE_CONSOLE_LOG" = "true" ] && [ "$ENABLE_FILE_LOG" = "false" ]; then
    echo "仅输出到终端..."
    $RUN_CMD
else
    echo "警告：没有启用任何日志输出！"
    $RUN_CMD
fi

echo ""
echo "程序已退出。"
if [ "$ENABLE_FILE_LOG" = "true" ]; then
    echo "日志文件保存在: $LOG_FILE"
fi
