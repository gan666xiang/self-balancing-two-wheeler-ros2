#include "balance_assist_controller/balance_controller.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <unsupported/Eigen/MatrixFunctions>

using namespace Eigen;

namespace balance_assist_controller
{

std::tuple<double, double, double, double>
BalanceController::theta_integral_eso_update(
    const RobotState& state,
    const Eigen::Vector2d& u_control_deviation,
    double dt,
    const std::map<std::string, double>& work_point_params,
    double u0)
{
    /**
     * 扩张状态观测器更新函数（与MPC线性化模型一致）
     *
     * 观测器方程（偏差形式）：
     * ˙p̂ = A₃₂·θ + A₃₄·(û-u₀) + B₃₁·δ̃ + B₃₂·F̃ₓf + f̂₁ + β₁·(p-p̂)
     * ˙û = A₄₄·(û-u₀) + B₄₁·δ̃ + B₄₂·F̃ₓf + f̂₂ + β₂·(u-û)
     * ˙f̂₁ = β₃·(p-p̂)
     * ˙f̂₂ = β₄·(u-û)
     */

    // 1. 提取真实测量值
    double u_now = state.u;
    double theta_now = state.theta;
    double p_now = state.p;

    // 2. 初始化ESO状态（首次调用时）
    if (!control_states_.mpc_eso_state.initialized)
    {
        control_states_.mpc_eso_state.p_hat = p_now;
        control_states_.mpc_eso_state.u_hat = u_now;

        // 扰动初始化为0（让ESO自己收敛到真实扰动）
        control_states_.mpc_eso_state.f_p_hat = 0.0;
        control_states_.mpc_eso_state.f_u_hat = 0.0;

        control_states_.mpc_eso_state.initialized = true;

        RCLCPP_INFO(this->get_logger(),
                    "MPC-ESO初始化: p_hat=%.4f, u_hat=%.4f, f_p_hat=0.0, f_u_hat=0.0",
                    control_states_.mpc_eso_state.p_hat,
                    control_states_.mpc_eso_state.u_hat);
    }

    // 3. 获取当前ESO状态
    double p_hat = control_states_.mpc_eso_state.p_hat;
    double u_hat = control_states_.mpc_eso_state.u_hat;
    double f_p_hat = control_states_.mpc_eso_state.f_p_hat;
    double f_u_hat = control_states_.mpc_eso_state.f_u_hat;

    // 4. 提取系统矩阵元素
    double A_32 = work_point_params.at("A_32");  // S·M·g
    double A_34 = work_point_params.at("A_34");  // A_pu
    double A_44 = work_point_params.at("A_44");  // -D/M
    double B_31 = work_point_params.at("B_31");  // B_p_delta
    double B_32 = work_point_params.at("B_32");  // B_p_Fxf
    double B_41 = work_point_params.at("B_41");  // B_u_delta
    double B_42 = work_point_params.at("B_42");  // B_u_Fxf

    // 5. 提取控制输入偏差
    double delta_tilde = u_control_deviation(0);  // δ̃
    double F_xf_tilde = u_control_deviation(1);   // F̃ₓf

    // 6. 计算偏差状态
    double u_tilde = u_now - u0;           // 真实速度偏差
    double u_hat_tilde = u_hat - u0;       // 估计速度偏差

    // 7. 输出误差
    double e_p = p_now - p_hat;            // p的观测误差
    double e_u = u_tilde - u_hat_tilde;    // u偏差的观测误差

    // 8. 计算观测器增益（韩京清标准配置）
    double W_o = config_.MPC_ESO_WO;

    // 自适应增益（可选）
    double adaptive_factor_p = 1.0;
    double adaptive_factor_u = 1.0;

    if (config_.MPC_ESO_ADAPTIVE_GAIN)
    {
        double e_p_abs = std::abs(e_p);
        double e_u_abs = std::abs(e_u);

        double error_threshold_p = config_.MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_P * M_PI / 180.0;
        double error_threshold_u = config_.MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_U;

        adaptive_factor_p = 2.5 + 1.0 / (1.0 + std::exp(-5.0 * (e_p_abs - error_threshold_p)));
        adaptive_factor_u = 2.5 + 1.0 / (1.0 + std::exp(-5.0 * (e_u_abs - error_threshold_u)));
    }

    // 韩京清标准配置增益
    double beta_1 = 2.0 * W_o * adaptive_factor_p;
    double beta_2 = 2.0 * W_o * adaptive_factor_u;
    double beta_3 = W_o * W_o * adaptive_factor_p;
    double beta_4 = W_o * W_o * adaptive_factor_u;

    // 9. 观测器方程（连续时间）
    double p_hat_dot = A_32 * theta_now +
                       A_34 * u_hat_tilde +
                       B_31 * delta_tilde +
                       B_32 * F_xf_tilde +
                       f_p_hat +
                       beta_1 * e_p;

    double u_hat_dot = A_44 * u_hat_tilde +
                       B_41 * delta_tilde +
                       B_42 * F_xf_tilde +
                       f_u_hat +
                       beta_2 * e_u;

    double f_p_hat_dot = beta_3 * e_p;
    double f_u_hat_dot = beta_4 * e_u;

    // 10. 离散化更新（欧拉法）
    control_states_.mpc_eso_state.p_hat += p_hat_dot * dt;
    control_states_.mpc_eso_state.u_hat += u_hat_dot * dt;
    control_states_.mpc_eso_state.f_p_hat += f_p_hat_dot * dt;
    control_states_.mpc_eso_state.f_u_hat += f_u_hat_dot * dt;

    // 11. 扰动估计饱和限制（配置文件中的值已经是rad/s²和m/s²）
    double f_p_max = config_.MPC_ESO_DISTURBANCE_LIMIT_P;  // rad/s²
    double f_u_max = config_.MPC_ESO_DISTURBANCE_LIMIT_U;  // m/s²

    control_states_.mpc_eso_state.f_p_hat = BalanceController::clamp(
        control_states_.mpc_eso_state.f_p_hat, -f_p_max, f_p_max);
    control_states_.mpc_eso_state.f_u_hat = BalanceController::clamp(
        control_states_.mpc_eso_state.f_u_hat, -f_u_max, f_u_max);

    // 调试日志（节流输出）
    RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 2000,
                         "ESO更新: e_p=%.4f rad/s, e_u=%.4f m/s, "
                         "f_p_dot=%.4f, f_u_dot=%.4f, "
                         "β1=%.2f, β3=%.2f, "
                         "控制输入: δ̃=%.4f, F̃_xf=%.2f",
                         e_p, e_u, f_p_hat_dot, f_u_hat_dot,
                         beta_1, beta_3,
                         delta_tilde, F_xf_tilde);

    // 12. 返回扰动估计和状态估计
    return std::make_tuple(
        control_states_.mpc_eso_state.f_p_hat,
        control_states_.mpc_eso_state.f_u_hat,
        control_states_.mpc_eso_state.p_hat,
        control_states_.mpc_eso_state.u_hat
    );
}

// ============================================================================
// 扰动预测辅助函数实现
// ============================================================================

/**
 * @brief 参数化扰动辨识函数
 *
 * 使用滑动窗口内的ESO扰动估计历史数据，通过线性最小二乘辨识参数化模型的参数。
 *
 * 扰动模型：
 * f̂₁(t) = f₁ + (C₁ + C₂t + (A₃₄(D₂ - ωD₁)/2)t² - (A₃₄ωD₂/6)t³) e^(-ωt)
 * f̂₂(t) = f₂ + (D₁ + D₂t) e^(-ωt)
 *
 * @param f1_history f₁的历史数据（滑动窗口）
 * @param f2_history f₂的历史数据（滑动窗口）
 * @param dt 采样时间
 * @param A_34 系统矩阵元素 A₃₄（p对u的耦合系数）
 * @param omega 衰减率 ω
 * @param theta_out 输出：辨识的参数向量 [f₁, f₂, C₁, C₂, D₁, D₂]
 * @return 辨识是否成功
 */
bool BalanceController::parametric_disturbance_identification(
    const std::deque<double>& f1_history,
    const std::deque<double>& f2_history,
    double dt,
    double A_34,
    double omega,
    Eigen::VectorXd& theta_out)
{
    int window_size = config_.MPC_ESO_PARAM_WINDOW_SIZE;

    // 检查历史数据是否足够
    if (static_cast<int>(f1_history.size()) < window_size ||
        static_cast<int>(f2_history.size()) < window_size) {
        return false;  // 数据不足，无法辨识
    }

    // 提取最近window_size个数据点
    int N = window_size;
    Eigen::VectorXd f1_data(N);
    Eigen::VectorXd f2_data(N);

    for (int i = 0; i < N; ++i) {
        f1_data(i) = f1_history[f1_history.size() - N + i];
        f2_data(i) = f2_history[f2_history.size() - N + i];
    }

    // 构造观测矩阵 Z_sw (2N × 6)
    Eigen::MatrixXd Z_sw(2 * N, 6);
    Eigen::VectorXd f_sw(2 * N);

    for (int i = 0; i < N; ++i) {
        // 关键：时间相对于窗口最后一个点（当前时刻）
        // i=0对应最早的点，i=N-1对应当前时刻
        double t_i = (i - (N - 1)) * dt;  // 相对于当前时刻的时间（负值表示过去）
        double exp_i = std::exp(-omega * t_i);

        // 构造 H₁(t_i) - f₁方程的观测向量
        // H₁(t) = [1, 0, e^(-ωt), te^(-ωt), h₁₅(t), h₁₆(t)]
        double h15 = -(A_34 * omega / 2.0) * t_i * t_i * exp_i;
        double h16 = A_34 * t_i * t_i * exp_i * (0.5 - omega * t_i / 6.0);

        Z_sw(2*i, 0) = 1.0;
        Z_sw(2*i, 1) = 0.0;
        Z_sw(2*i, 2) = exp_i;
        Z_sw(2*i, 3) = t_i * exp_i;
        Z_sw(2*i, 4) = h15;
        Z_sw(2*i, 5) = h16;

        // 构造 H₂(t_i) - f₂方程的观测向量
        // H₂(t) = [0, 1, 0, 0, e^(-ωt), te^(-ωt)]
        Z_sw(2*i + 1, 0) = 0.0;
        Z_sw(2*i + 1, 1) = 1.0;
        Z_sw(2*i + 1, 2) = 0.0;
        Z_sw(2*i + 1, 3) = 0.0;
        Z_sw(2*i + 1, 4) = exp_i;
        Z_sw(2*i + 1, 5) = t_i * exp_i;

        // 填充观测向量
        f_sw(2*i) = f1_data(i);
        f_sw(2*i + 1) = f2_data(i);
    }

    // 最小二乘辨识（带正则化）
    try {
        double lambda_reg = config_.MPC_ESO_PARAM_REGULARIZATION;
        // θ̂ = (Z^T Z + λI)^(-1) Z^T f
        Eigen::MatrixXd ZTZ = Z_sw.transpose() * Z_sw;
        Eigen::MatrixXd ZTZ_reg = ZTZ + lambda_reg * Eigen::MatrixXd::Identity(6, 6);
        theta_out = ZTZ_reg.ldlt().solve(Z_sw.transpose() * f_sw);

        return true;  // [f₁, f₂, C₁, C₂, D₁, D₂]
    }
    catch (const std::exception& e) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 5000,
                             "参数辨识失败: %s", e.what());
        return false;
    }
}

/**
 * @brief 参数化扰动预测函数
 *
 * 使用辨识的参数预测未来N_pred步的扰动序列。
 *
 * @param theta 辨识的参数向量 [f₁, f₂, C₁, C₂, D₁, D₂]
 * @param dt 采样时间
 * @param N_pred 预测步数（MPC预测时域）
 * @param A_34 系统矩阵元素 A₃₄
 * @param omega 衰减率 ω
 * @param f_pred_out 输出：预测的扰动序列，形状为 (2 × N_pred)，第一行为f₁，第二行为f₂
 */
void BalanceController::parametric_disturbance_prediction(
    const Eigen::VectorXd& theta,
    double dt,
    int N_pred,
    double A_34,
    double omega,
    Eigen::MatrixXd& f_pred_out)
{
    // 提取参数
    double f1 = theta(0);
    double f2 = theta(1);
    double C1 = theta(2);
    double C2 = theta(3);
    double D1 = theta(4);
    double D2 = theta(5);

    // 初始化预测序列
    f_pred_out.resize(2, N_pred);

    for (int k = 0; k < N_pred; ++k) {
        // 预测从当前时刻开始（k=0时t_k=0，对应当前时刻）
        double t_k = k * dt;  // 相对于当前时刻的时间（从0开始）
        double exp_k = std::exp(-omega * t_k);

        // 预测 f₁(t_k)
        double f1_pred = f1 +
                        (C1 + C2 * t_k +
                         (A_34 * (D2 - omega * D1) / 2.0) * t_k * t_k -
                         (A_34 * omega * D2 / 6.0) * t_k * t_k * t_k) * exp_k;

        // 预测 f₂(t_k)
        double f2_pred = f2 + (D1 + D2 * t_k) * exp_k;

        f_pred_out(0, k) = f1_pred;
        f_pred_out(1, k) = f2_pred;
    }
}

/**
 * @brief 计算扰动补偿权重
 *
 * 根据当前时间计算扰动补偿的权重，实现渐进式启用。
 *
 * @param current_time 当前时间
 * @param start_time 补偿开始时间
 * @param transition_time 补偿过渡时间
 * @return 补偿权重 (0.0 到 1.0)
 */
double BalanceController::compute_compensation_weight(
    double current_time,
    double start_time,
    double transition_time)
{
    if (current_time < start_time) {
        // 补偿开始前：权重为0
        return 0.0;
    }
    else if (transition_time > 0.0 && current_time < start_time + transition_time) {
        // 过渡期：权重从0线性增加到1
        double transition_progress = (current_time - start_time) / transition_time;
        return transition_progress;
    }
    else {
        // 补偿完全启用：权重为1
        return 1.0;
    }
}

// =============== θ积分MPC-ESO控制器（基础版本：仅ESO，暂不含参数化预测）===============
std::pair<double, double>
BalanceController::theta_integral_mpc_eso_discrete(
    const RobotState& state, double theta_cmd, double F_xf_PID, double dt)
{
    /**
     * 基于ESO的θ积分扩展状态MPC控制器
     *
     * 与普通MPC的主要区别：
     * 1. 使用ESO估计扰动 f̂₁ (对p方程) 和 f̂₂ (对u方程)
     * 2. 将扰动估计纳入MPC预测模型（前馈补偿）
     * 3. 提高对未建模动态和外部扰动的鲁棒性
     */

    // 提取状态
    double u_now = state.u;
    // double v_now = state.v;
    double v_now = 0.0;
    // double r_now = state.r;
    double r_now = 0.0;
    double theta_now = state.theta;
    double p_now = state.p;
    double delta_now = state.delta;



    // 工作点参数
    double theta0 = theta_cmd;
    double p0 = 0.0;
    double current_time = get_time_seconds();
    double u0 = get_dynamic_target_speed(current_time);
    double z0 = 0.0;

    // 物理参数（与theta_integral_mpc_discrete相同）
    double C_alpha_f = config_.MODEL_C_ALPHA_F;
    double C_alpha_r = config_.MODEL_C_ALPHA_F;
    double l_f = config_.MODEL_L_F;
    double l_r = config_.MODEL_L_R;
    double h = config_.MODEL_H;
    double I_xx = config_.MODEL_I_XX;
    double M = config_.MASS;
    double g = config_.GRAVITY;

    // 阻力系数
    double rho = 1.29;
    double Cd = 0.65;
    double A_frontal = 0.55;
    double D = 0.5 * rho * Cd * A_frontal;

    // 计算实时阻力项（与普通MPC一致）
    double F_drag = D * u_now * std::abs(u_now);

    // 计算工作点
    double safe_u0_squared = std::max(0.1, u0 * u0);
    double delta_eq_ref = (C_alpha_f * (v_now + l_f * r_now) +
                           C_alpha_r * (v_now - l_r * r_now)) /
                          (safe_u0_squared * (C_alpha_f - F_drag / std::max(0.01, std::abs(u0))));
    delta_eq_ref = BalanceController::clamp(delta_eq_ref, -config_.MAX_STEER, config_.MAX_STEER);
    double delta0 = delta_eq_ref;
    double F_xf0 = F_drag / std::cos(delta_eq_ref) + F_xf_PID;

    // 构造系统矩阵（与theta_integral_mpc_discrete相同）
    double S = h / I_xx;
    double A_pu = S * (C_alpha_f * std::cos(delta0) * (v_now + l_f * r_now) +
                       C_alpha_r * (v_now - l_r * r_now)) / safe_u0_squared;

    // 准备工作点参数字典（用于ESO）
    std::map<std::string, double> work_point_params;
    work_point_params["A_32"] = S * M * g;
    work_point_params["A_34"] = A_pu;
    work_point_params["A_44"] = -D / M;

    // 计算B矩阵元素
    double term1_B_p_delta = -F_xf0 * std::cos(delta0);
    double term2_B_p_delta = C_alpha_f / std::max(0.1, std::abs(u0)) *
                             (v_now + l_f * r_now) * std::sin(delta0);
    double term3_B_p_delta = C_alpha_f * (std::cos(delta0) - delta0 * std::sin(delta0));
    double B_p_delta = S * (term1_B_p_delta + term2_B_p_delta + term3_B_p_delta);
    double B_p_Fxf = -S * std::sin(delta0);
    double B_u_delta = -F_xf0 * std::sin(delta0) / M;
    double B_u_Fxf = std::cos(delta0) / M;

    work_point_params["B_31"] = B_p_delta;
    work_point_params["B_32"] = B_p_Fxf;
    work_point_params["B_41"] = B_u_delta;
    work_point_params["B_42"] = B_u_Fxf;

    // === 步骤1：调用ESO更新函数，获取扰动估计（ESO始终运行） ===
    double f_p_hat = 0.0;
    double f_u_hat = 0.0;

    // 计算当前控制输入偏差
    // 关键修复：使用上一时刻的实际控制输入，而不是硬编码为0
    double delta_tilde = 0.0;
    double F_xf_tilde = 0.0;

    if (control_states_.mpc_eso_initialized)
    {
        // 使用上一时刻MPC计算的控制输入偏差
        delta_tilde = control_states_.mpc_eso_last_control_input(0);
        F_xf_tilde = control_states_.mpc_eso_last_control_input(1);
    }
    else
    {
        // 首次调用：使用当前测量值与工作点的偏差作为初始估计
        delta_tilde = delta_now - delta0;
        F_xf_tilde = 0.0;  // 首次调用时没有历史控制输入
    }

    Eigen::Vector2d u_control_deviation;
    u_control_deviation << delta_tilde, F_xf_tilde;

    // 调用ESO更新（始终运行以持续观测扰动）
    auto [f_p, f_u, p_hat, u_hat] = theta_integral_eso_update(
        state, u_control_deviation, dt, work_point_params, u0);

    f_p_hat = f_p;
    f_u_hat = f_u;

    // 更新MPC-ESO状态（用于发布）
    control_states_.mpc_eso_state.f_p_hat = f_p;
    control_states_.mpc_eso_state.f_u_hat = f_u;
    control_states_.mpc_eso_state.p_hat = p_hat;
    control_states_.mpc_eso_state.u_hat = u_hat;

    // 日志输出（节流）
    RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 2000,
                         "MPC-ESO: f_p=%.4f rad/s², f_u=%.4f m/s², p_hat=%.4f rad/s, u_hat=%.4f m/s",
                         f_p_hat, f_u_hat, p_hat, u_hat);

    // === 步骤2：计算扰动补偿权重（根据enabled参数和时间渐进式启用）===
    double compensation_weight = 0.0;
    double sim_time = control_states_.sim_time;

    // 只有当MPC_ESO_ENABLED为true时才应用扰动补偿
    if (config_.MPC_ESO_ENABLED)
    {
        if (sim_time < config_.MPC_ESO_COMPENSATION_START_TIME)
        {
            // 补偿开始前：权重为0
            compensation_weight = 0.0;
        }
        else if (sim_time < config_.MPC_ESO_COMPENSATION_START_TIME + config_.MPC_ESO_COMPENSATION_TRANSITION_TIME)
        {
            // 过渡期：权重从0线性增加到1
            double transition_progress = (sim_time - config_.MPC_ESO_COMPENSATION_START_TIME) /
                                         config_.MPC_ESO_COMPENSATION_TRANSITION_TIME;
            compensation_weight = transition_progress;
        }
        else
        {
            // 补偿完全启用：权重为1
            compensation_weight = 1.0;
        }
    }
    else
    {
        // MPC_ESO_ENABLED为false：ESO观测但不应用补偿
        compensation_weight = 0.0;
    }

    // 应用权重到扰动估计
    double f_p_hat_weighted = compensation_weight * f_p_hat;
    double f_u_hat_weighted = compensation_weight * f_u_hat;

    // 发布MPC-ESO扰动估计（用于三种方法统一录包对比）
    if (mpc_eso_estimate_publisher_)
    {
        can_msgs::msg::MpcEsoEstimate estimate_msg;
        estimate_msg.header.stamp = this->get_clock()->now();
        estimate_msg.sim_time = control_states_.sim_time;
        estimate_msg.method = config_.MPC_ESO_METHOD;
        estimate_msg.eso_enabled = config_.MPC_ESO_ENABLED;
        estimate_msg.params_valid = control_states_.disturbance_prediction_state_.params_valid;
        estimate_msg.compensation_weight = compensation_weight;
        estimate_msg.p_hat = p_hat;
        estimate_msg.u_hat = u_hat;
        estimate_msg.f_p_hat = f_p_hat;
        estimate_msg.f_u_hat = f_u_hat;
        estimate_msg.f_p_hat_weighted = f_p_hat_weighted;
        estimate_msg.f_u_hat_weighted = f_u_hat_weighted;
        mpc_eso_estimate_publisher_->publish(estimate_msg);
    }

    // 日志输出补偿状态（仅在关键时刻）
    static bool compensation_started_logged = false;
    static bool compensation_completed_logged = false;
    static bool eso_disabled_logged = false;

    if (!config_.MPC_ESO_ENABLED && !eso_disabled_logged)
    {
        RCLCPP_WARN(this->get_logger(),
                    "MPC-ESO扰动补偿已禁用 | ESO仍在观测但不应用补偿到MPC");
        eso_disabled_logged = true;
    }

    if (config_.MPC_ESO_ENABLED && compensation_weight > 0.0 && !compensation_started_logged)
    {
        RCLCPP_INFO(this->get_logger(),
                    "扰动补偿启动 | 时间: %.1fs | 开始渐进式启用", sim_time);
        compensation_started_logged = true;
    }

    if (config_.MPC_ESO_ENABLED && compensation_weight >= 1.0 && !compensation_completed_logged)
    {
        RCLCPP_INFO(this->get_logger(),
                    "扰动补偿完全启用 | 时间: %.1fs | 权重: 100%%", sim_time);
        compensation_completed_logged = true;
    }

    // === 步骤3：使用MPC-ESO专用权重矩阵求解MPC问题（完整MPC实现+扰动补偿）===

    // 使用步骤1中已经计算的系统矩阵元素（S, A_pu, B_p_delta等）
    // 注意：S已在步骤1中定义，这里直接使用
    double A21 = S * M * g;
    double A23 = A_pu;  // 已在步骤1中计算

    // 连续时间A矩阵 - 状态顺序: [z, θ, p, u]
    Eigen::Matrix4d A_c = Eigen::Matrix4d::Zero();
    A_c << 0, 1, 0, 0,        // ż = θ
           0, 0, 1, 0,        // θ̇ = p
           0, A21, 0, A23,    // ṗ = ...
           0, 0, 0, -D / M;   // u̇ = ...

    // 连续时间B矩阵 - 控制输入顺序: [δ, F_xf]
    // 使用步骤1中已经计算的B矩阵元素
    double B01 = 0, B02 = 0;  // z不受控制影响
    double B11 = 0, B12 = 0;  // θ不受控制影响
    double B21 = B_p_delta;   // 已在步骤1中计算
    double B22 = B_p_Fxf;     // 已在步骤1中计算
    double B31 = B_u_delta;   // 已在步骤1中计算
    double B32 = B_u_Fxf;     // 已在步骤1中计算

    Eigen::Matrix<double, 4, 2> B_c = Eigen::Matrix<double, 4, 2>::Zero();
    B_c << B01, B02,
           B11, B12,
           B21, B22,
           B31, B32;

    // 构造扰动输入矩阵E（用于前馈补偿）
    Eigen::Matrix<double, 4, 2> E_c = Eigen::Matrix<double, 4, 2>::Zero();
    E_c << 0, 0,      // z不受扰动影响
           0, 0,      // θ不受扰动影响
           1, 0,      // p受f_p影响
           0, 1;      // u受f_u影响

    // 离散化系统
    Eigen::Matrix4d A_d = (A_c * dt).exp();
    Eigen::Matrix4d A_c_inv;
    double det = A_c.determinant();
    if (std::abs(det) > 1e-10)
    {
        A_c_inv = A_c.inverse();
    }
    else
    {
        A_c_inv = A_c.completeOrthogonalDecomposition().pseudoInverse();
    }
    Eigen::Matrix<double, 4, 2> B_d = A_c_inv * (A_d - Eigen::Matrix4d::Identity()) * B_c;
    Eigen::Matrix<double, 4, 2> E_d = A_c_inv * (A_d - Eigen::Matrix4d::Identity()) * E_c;

    // MPC-ESO专用参数
    int N_mpc = config_.MPC_ESO_PREDICTION_HORIZON;
    int M_mpc = config_.MPC_ESO_CONTROL_HORIZON;
    Eigen::Matrix4d Q_mpc = config_.MPC_ESO_Q_THETA_INTEGRAL;
    Eigen::Matrix2d R_mpc = config_.MPC_ESO_R_THETA_INTEGRAL;
    Eigen::Matrix2d Rd_mpc = config_.MPC_ESO_RD_THETA_INTEGRAL;

    // 维护θ积分状态
    if (!control_states_.theta_integral_initialized)
    {
        control_states_.theta_integral = 0.0;
        control_states_.theta_integral_initialized = true;
    }

    // 带死区的积分累积
    if (std::abs(theta_now) > config_.THETA_INTEGRAL_DEADZONE)
    {
        control_states_.theta_integral += theta_now * dt;
    }

    // 当前状态偏差 - 状态顺序: [z, θ, p, u]
    Eigen::Vector4d x_deviation;
    x_deviation << control_states_.theta_integral - z0,
                   theta_now - theta0,
                   p_now - p0,
                   u_now - u0;

    // 初始化上一时刻控制输入
    if (!control_states_.mpc_eso_initialized)
    {
        control_states_.mpc_eso_last_control_input << 0.0, 0.0;
        control_states_.mpc_eso_initialized = true;
    }

    // 构造MPC预测矩阵
    const int state_dim = 4;
    const int control_dim = 2;
    const int pred_state_dim = state_dim * N_mpc;
    const int pred_control_dim = control_dim * M_mpc;

    Eigen::MatrixXd Phi(pred_state_dim, state_dim);
    Eigen::MatrixXd Theta(pred_state_dim, pred_control_dim);
    Eigen::VectorXd Gamma(pred_state_dim);  // 扰动影响向量
    Phi.setZero();
    Theta.setZero();
    Gamma.setZero();

    // 构造Φ矩阵
    Eigen::Matrix4d A_power = A_d;
    for (int i = 0; i < N_mpc; ++i)
    {
        Phi.block<4, 4>(i * state_dim, 0) = A_power;
        A_power = A_power * A_d;
    }

    // 构造Θ矩阵（控制输入影响）
    for (int i = 0; i < N_mpc; ++i)
    {
        for (int j = 0; j <= std::min(i, M_mpc - 1); ++j)
        {
            Eigen::Matrix4d A_power = Eigen::Matrix4d::Identity();
            for (int k = 0; k < (i - j); ++k)
            {
                A_power = A_power * A_d;
            }
            Theta.block<4, 2>(i * state_dim, j * control_dim) = A_power * B_d;
        }

        // 对于i >= M的行，累加后续控制输入影响
        if (i >= M_mpc)
        {
            Eigen::Matrix4d cumulative = Eigen::Matrix4d::Zero();
            for (int k = M_mpc; k <= i; ++k)
            {
                Eigen::Matrix4d A_power = Eigen::Matrix4d::Identity();
                for (int p = 0; p < (i - k); ++p)
                {
                    A_power = A_power * A_d;
                }
                cumulative += A_power;
            }
            Theta.block<4, 2>(i * state_dim, (M_mpc - 1) * control_dim) += cumulative * B_d;
        }
    }

    // 构造Γ矩阵（扰动影响）- 关键：ESO扰动补偿
    // 根据配置选择扰动补偿方法
    Eigen::MatrixXd f_sequence(2, N_mpc);  // 扰动序列 (2 × N_mpc)

    if (config_.MPC_ESO_METHOD == "PARAMETRIC_PREDICTION") {
        // 方法：参数化扰动预测

        // 1. 更新滑动窗口历史数据（始终进行，用于ESO收敛）
        control_states_.disturbance_prediction_state_.f1_history.push_back(f_p_hat);
        control_states_.disturbance_prediction_state_.f2_history.push_back(f_u_hat);
        control_states_.disturbance_prediction_state_.time_history.push_back(sim_time);

        // 限制窗口大小
        int window_size = config_.MPC_ESO_PARAM_WINDOW_SIZE;
        if (static_cast<int>(control_states_.disturbance_prediction_state_.f1_history.size()) > window_size) {
            control_states_.disturbance_prediction_state_.f1_history.pop_front();
        }
        if (static_cast<int>(control_states_.disturbance_prediction_state_.f2_history.size()) > window_size) {
            control_states_.disturbance_prediction_state_.f2_history.pop_front();
        }
        if (static_cast<int>(control_states_.disturbance_prediction_state_.time_history.size()) > window_size) {
            control_states_.disturbance_prediction_state_.time_history.pop_front();
        }

        // 2. 参数辨识（每隔一定步数辨识一次，始终进行）
        control_states_.disturbance_prediction_state_.identification_counter++;
        int identification_interval = config_.MPC_ESO_PARAM_IDENTIFICATION_INTERVAL;

        if (control_states_.disturbance_prediction_state_.identification_counter >= identification_interval) {
            control_states_.disturbance_prediction_state_.identification_counter = 0;

            // 确定衰减率 ω
            double omega = config_.MPC_ESO_PARAM_OMEGA;
            if (omega <= 0.0) {
                omega = config_.MPC_ESO_WO;  // 使用ESO带宽作为衰减率
            }

            // 调用辨识函数
            Eigen::VectorXd theta_identified;
            bool identification_success = parametric_disturbance_identification(
                control_states_.disturbance_prediction_state_.f1_history,
                control_states_.disturbance_prediction_state_.f2_history,
                dt,
                A_pu,  // A_34
                omega,
                theta_identified
            );

            if (identification_success) {
                control_states_.disturbance_prediction_state_.params = theta_identified;
                control_states_.disturbance_prediction_state_.params_valid = true;

                // 日志输出（节流）
                RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 5000,
                                     "扰动参数辨识成功 | f₁=%.4f, f₂=%.4f, C₁=%.4f, C₂=%.4f, D₁=%.4f, D₂=%.4f",
                                     theta_identified(0), theta_identified(1), theta_identified(2),
                                     theta_identified(3), theta_identified(4), theta_identified(5));
            }
        }

        // 4. 构造扰动序列（根据配置和补偿权重决定是否使用预测）
        bool use_prediction = config_.MPC_ESO_USE_PREDICTION_IN_MPC;

        if (use_prediction && control_states_.disturbance_prediction_state_.params_valid && compensation_weight > 0.0) {
            // 使用参数化预测（带权重）
            double omega = config_.MPC_ESO_PARAM_OMEGA;
            if (omega <= 0.0) {
                omega = config_.MPC_ESO_WO;
            }

            Eigen::MatrixXd f_pred_mpc;
            parametric_disturbance_prediction(
                control_states_.disturbance_prediction_state_.params,
                dt,
                N_mpc,
                A_pu,
                omega,
                f_pred_mpc
            );

            // 应用补偿权重
            for (int k = 0; k < N_mpc; ++k) {
                f_sequence(0, k) = compensation_weight * f_pred_mpc(0, k);  // f_p
                f_sequence(1, k) = compensation_weight * f_pred_mpc(1, k);  // f_u
            }
        }
        else {
            // 降级为恒定假设（FEEDFORWARD，带权重）
            for (int k = 0; k < N_mpc; ++k) {
                f_sequence(0, k) = f_p_hat_weighted;
                f_sequence(1, k) = f_u_hat_weighted;
            }
        }
    }
    else if (config_.MPC_ESO_METHOD == "FEEDFORWARD") {
        // 方法：前馈补偿（假设扰动在预测时域内恒定，带权重）
        for (int k = 0; k < N_mpc; ++k) {
            f_sequence(0, k) = f_p_hat_weighted;
            f_sequence(1, k) = f_u_hat_weighted;
        }
    }
    else {
        // 方法：不考虑扰动（降级为普通MPC）
        f_sequence.setZero();
    }

    // 仅在参数化预测模式下发布预测时域使用的扰动序列
    if (config_.MPC_ESO_METHOD == "PARAMETRIC_PREDICTION" && mpc_eso_sequence_publisher_)
    {
        can_msgs::msg::MpcEsoPrediction seq_msg;
        seq_msg.header.stamp = this->get_clock()->now();
        seq_msg.sim_time = control_states_.sim_time;
        seq_msg.method = config_.MPC_ESO_METHOD;
        seq_msg.params_valid = control_states_.disturbance_prediction_state_.params_valid;
        seq_msg.use_prediction_in_mpc = config_.MPC_ESO_USE_PREDICTION_IN_MPC;
        seq_msg.compensation_weight = compensation_weight;
        seq_msg.horizon = static_cast<uint32_t>(N_mpc);
        seq_msg.dt = dt;

        const auto & params = control_states_.disturbance_prediction_state_.params;
        seq_msg.params.reserve(static_cast<size_t>(params.size()));
        for (int i = 0; i < params.size(); ++i) {
            seq_msg.params.push_back(params(i));
        }

        seq_msg.f_p_seq.reserve(static_cast<size_t>(N_mpc));
        seq_msg.f_u_seq.reserve(static_cast<size_t>(N_mpc));
        for (int k = 0; k < N_mpc; ++k) {
            seq_msg.f_p_seq.push_back(f_sequence(0, k));
            seq_msg.f_u_seq.push_back(f_sequence(1, k));
        }
        mpc_eso_sequence_publisher_->publish(seq_msg);
    }

    // 使用扰动序列构造Γ矩阵
    for (int i = 0; i < N_mpc; ++i)
    {
        Eigen::Vector4d cumulative_disturbance = Eigen::Vector4d::Zero();
        for (int k = 0; k <= i; ++k)
        {
            Eigen::Matrix4d A_power = Eigen::Matrix4d::Identity();
            for (int p = 0; p < (i - k); ++p)
            {
                A_power = A_power * A_d;
            }
            // 使用时变扰动序列
            Eigen::Vector2d f_k;
            f_k << f_sequence(0, k), f_sequence(1, k);
            cumulative_disturbance += A_power * E_d * f_k;
        }
        Gamma.segment<4>(i * state_dim) = cumulative_disturbance;
    }

    // ========== 计算终端代价矩阵 P_terminal ==========
    Eigen::Matrix4d P_terminal;

    if (!config_.MPC_ESO_USE_TERMINAL_COST)
    {
        // 不使用终端代价：P = Q
        P_terminal = Q_mpc;
    }
    else if (config_.MPC_ESO_TERMINAL_COST_METHOD == "DARE")
    {
        // 方法1：求解DARE（理论最优）
        try {
            P_terminal = solve_discrete_are(A_d, B_d, Q_mpc, R_mpc);

            // 验证正定性
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> es(P_terminal);
            if (es.eigenvalues().minCoeff() < 1e-6) {
                throw std::runtime_error("P矩阵不是正定的");
            }

            RCLCPP_INFO_ONCE(this->get_logger(),
                            "MPC-ESO使用DARE终端代价 | 特征值: [%.2e, %.2e, %.2e, %.2e]",
                            es.eigenvalues()(0), es.eigenvalues()(1),
                            es.eigenvalues()(2), es.eigenvalues()(3));
        }
        catch (const std::exception& e) {
            // 回退到自适应缩放
            double alpha = std::max(5.0, 50.0 / static_cast<double>(N_mpc));
            P_terminal = alpha * Q_mpc;

            RCLCPP_WARN_ONCE(this->get_logger(),
                            "MPC-ESO DARE失败(%s) | 使用自适应缩放 P=%.1f*Q",
                            e.what(), alpha);
        }
    }
    else if (config_.MPC_ESO_TERMINAL_COST_METHOD == "SCALED_Q")
    {
        // 方法2：固定倍数缩放
        P_terminal = config_.MPC_ESO_TERMINAL_COST_SCALE * Q_mpc;

        RCLCPP_INFO_ONCE(this->get_logger(),
                        "MPC-ESO使用固定缩放终端代价 | P=%.1f*Q",
                        config_.MPC_ESO_TERMINAL_COST_SCALE);
    }
    else if (config_.MPC_ESO_TERMINAL_COST_METHOD == "ADAPTIVE")
    {
        // 方法3：自适应缩放（根据预测时域）
        double alpha = std::clamp(
            50.0 / static_cast<double>(N_mpc),
            config_.MPC_ESO_TERMINAL_COST_ADAPTIVE_MIN,
            config_.MPC_ESO_TERMINAL_COST_ADAPTIVE_MAX
        );
        P_terminal = alpha * Q_mpc;

        RCLCPP_INFO_ONCE(this->get_logger(),
                        "MPC-ESO使用自适应终端代价 | α=%.2f (N=%d)",
                        alpha, N_mpc);
    }
    else
    {
        // 未知方法，回退到Q
        P_terminal = Q_mpc;
        RCLCPP_WARN_ONCE(this->get_logger(),
                        "未知的终端代价方法: %s，使用P=Q",
                        config_.MPC_ESO_TERMINAL_COST_METHOD.c_str());
    }

    // 构造权重矩阵（最后一步使用终端代价）
    Eigen::MatrixXd Q_bar(pred_state_dim, pred_state_dim);
    Q_bar.setZero();
    for (int i = 0; i < N_mpc - 1; ++i)
    {
        Q_bar.block<4, 4>(i * state_dim, i * state_dim) = Q_mpc;
    }
    // 最后一步使用终端代价矩阵
    Q_bar.block<4, 4>((N_mpc - 1) * state_dim, (N_mpc - 1) * state_dim) = P_terminal;

    Eigen::MatrixXd R_bar(pred_control_dim, pred_control_dim);
    R_bar.setZero();
    for (int i = 0; i < M_mpc; ++i)
    {
        R_bar.block<2, 2>(i * control_dim, i * control_dim) = R_mpc;
    }

    Eigen::MatrixXd Rd_bar(pred_control_dim, pred_control_dim);
    Rd_bar.setZero();
    for (int i = 0; i < M_mpc; ++i)
    {
        Rd_bar.block<2, 2>(i * control_dim, i * control_dim) = Rd_mpc;
    }

    // 构造控制增量矩阵
    Eigen::MatrixXd C_du(pred_control_dim, pred_control_dim);
    C_du.setIdentity();
    for (int i = 1; i < M_mpc; ++i)
    {
        C_du.block<2, 2>(i * control_dim, (i - 1) * control_dim) = -Eigen::Matrix2d::Identity();
    }

    Eigen::MatrixXd E_du(pred_control_dim, control_dim);
    E_du.setZero();
    E_du.block<2, 2>(0, 0) = Eigen::Matrix2d::Identity();

    // 二次规划问题: min 0.5*U'*H*U + f'*U
    // H = Θ'*Q_bar*Θ + R_bar + C_du'*Rd_bar*C_du
    Eigen::MatrixXd H = Theta.transpose() * Q_bar * Theta + R_bar +
                        C_du.transpose() * Rd_bar * C_du;

    // f = Θ'*Q_bar*(Φ*x(0) + Γ) - C_du'*Rd_bar*E_du*u(k-1)
    // 关键：加入扰动补偿项 Γ（已经包含了扰动序列的累积影响）
    Eigen::VectorXd f = Theta.transpose() * Q_bar * (Phi * x_deviation + Gamma) -
                        C_du.transpose() * Rd_bar * E_du * control_states_.mpc_eso_last_control_input;

    // 求解QP（无约束）
    Eigen::VectorXd U_opt(pred_control_dim);
    Eigen::MatrixXd H_reg = H + 1e-6 * Eigen::MatrixXd::Identity(pred_control_dim, pred_control_dim);
    // 先检查 H 和 f 是否已经异常
    if (!H_reg.allFinite() || !f.allFinite()) {
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *get_clock(), 500,
          "MPC-ESO NaN before solve: H_reg finite=%d, f finite=%d, "
          "dt=%.6f, u=%.3f, theta=%.4f, p=%.4f, "
          "f_p_hat=%.4f, f_u_hat=%.4f",
          H_reg.allFinite(),
          f.allFinite(),
          dt,
          u_now,
          theta_now,
          p_now,
          f_p_hat_weighted,
          f_u_hat_weighted);
    control_states_.mpc_eso_last_control_input << 0.0, 0.0;
    return std::make_pair(0.0, 0.0);
    }

    U_opt = -H_reg.lu().solve(f);

    // 再检查求解结果是否异常
    if (!U_opt.allFinite()) {
        RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *get_clock(), 500,
            "MPC-ESO NaN after solve: U_opt not finite, "
            "dt=%.6f, u=%.3f, theta=%.4f, p=%.4f, "
            "f_p_hat=%.4f, f_u_hat=%.4f",
             dt,
            u_now,
            theta_now,
            p_now,
            f_p_hat_weighted,
            f_u_hat_weighted);

    control_states_.mpc_eso_last_control_input << 0.0, 0.0;
    return std::make_pair(0.0, 0.0);
}


    // 提取第一个控制输入（滚动时域策略）
    Eigen::Vector2d u_control = U_opt.segment<2>(0);

    // 更新上一时刻控制输入
    control_states_.mpc_eso_last_control_input = u_control;

    // 实际控制输出 = 工作点值 + 偏差量
    double delta_cmd = delta0 + u_control(0);
    double F_xf_cmd = F_xf0 + u_control(1);

    // 控制指令限幅
    double F_max = config_.MAX_TORQUE / config_.WHEEL_RADIUS;
    F_xf_cmd = BalanceController::clamp(F_xf_cmd, -F_max, F_max);
    delta_cmd = BalanceController::clamp(delta_cmd, -config_.MAX_STEER, config_.MAX_STEER);

    // 日志输出（节流）
    RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 2000,
                         "MPC-ESO: u_ctrl=[%.3f, %.3f], f_comp=[%.3f, %.3f], F_xf=%.2f N, δ=%.2f°",
                         u_control(0), u_control(1),
                         f_p_hat_weighted, f_u_hat_weighted,
                         F_xf_cmd, delta_cmd * 180.0 / M_PI);

    return std::make_pair(F_xf_cmd, delta_cmd);
}

}  // namespace balance_assist_controller
