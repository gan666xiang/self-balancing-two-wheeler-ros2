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
namespace
{
constexpr double kDegToRad = M_PI / 180.0;
}

Eigen::Matrix2d BalanceController::solve_continuous_are(const Eigen::Matrix2d& A,
                                                        const Eigen::Matrix2d& B,
                                                        const Eigen::Matrix2d& Q,
                                                        const Eigen::Matrix2d& R)
{
  // 方法1: 使用Hamiltonian矩阵 + Schur分解 (最可靠)
  return solve_are_hamiltonian_schur(A, B, Q, R);

  // 方法2: Newton-Kleinman迭代 (备选方案)
  // return solve_are_newton_kleinman(A, B, Q, R);

  // 方法3: 简化的数值方法 (快速但不太精确)
  // return solve_are_simplified_numerical(A, B, Q, R);
}

// 方法1: Hamiltonian矩阵 + Schur分解方法
Eigen::Matrix2d BalanceController::solve_are_hamiltonian_schur(
    const Eigen::Matrix2d& A, const Eigen::Matrix2d& B, const Eigen::Matrix2d& Q,
    const Eigen::Matrix2d& R)
{
  // 检查输入矩阵的有效性
  if (R.determinant() == 0.0)
  {
    throw std::runtime_error("R矩阵奇异，无法求解CARE");
  }

  Eigen::Matrix2d R_inv = R.inverse();

  // 构造Hamiltonian矩阵 H = [A, -B*R^(-1)*B^T; -Q, -A^T]
  Eigen::Matrix4d H;
  H.block<2, 2>(0, 0) = A;
  H.block<2, 2>(0, 2) = -B * R_inv * B.transpose();
  H.block<2, 2>(2, 0) = -Q;
  H.block<2, 2>(2, 2) = -A.transpose();

  // 计算Schur分解
  Eigen::RealSchur<Eigen::Matrix4d> schur(H);
  if (schur.info() != Eigen::Success)
  {
    throw std::runtime_error("Schur分解失败");
  }

  Eigen::Matrix4d T = schur.matrixT();
  Eigen::Matrix4d U = schur.matrixU();

  // 分离稳定和不稳定的特征值
  std::vector<int> stable_indices;
  for (int i = 0; i < 4; ++i)
  {
    if (T(i, i) < 0)
    {  // 负实部特征值为稳定
      stable_indices.push_back(i);
    }
  }

  if (stable_indices.size() != 2)
  {
    throw std::runtime_error("没有找到恰好2个稳定特征值");
  }

  // 构造稳定子空间
  Eigen::Matrix<double, 4, 2> U_stable;
  for (int i = 0; i < 2; ++i)
  {
    U_stable.col(i) = U.col(stable_indices[i]);
  }

  // 提取U11和U21
  Eigen::Matrix2d U11 = U_stable.block<2, 2>(0, 0);
  Eigen::Matrix2d U21 = U_stable.block<2, 2>(2, 0);

  // 解 P = U21 * U11^(-1)
  if (U11.determinant() == 0.0)
  {
    throw std::runtime_error("U11矩阵奇异，无法求解P");
  }

  Eigen::Matrix2d P = U21 * U11.inverse();

  // 验证解的正确性
  Eigen::Matrix2d residual =
      A.transpose() * P + P * A - P * B * R_inv * B.transpose() * P + Q;
  if (residual.norm() > 1e-6)
  {
    // 注意：这里不能使用this->get_logger()，因为不是成员函数
    // 如果需要日志记录，应该在调用处添加
  }

  return P;
}

// 方法2: Newton-Kleinman迭代方法
Eigen::Matrix2d BalanceController::solve_are_newton_kleinman(
    const Eigen::Matrix2d& A, const Eigen::Matrix2d& B, const Eigen::Matrix2d& Q,
    const Eigen::Matrix2d& R)
{
  // 检查输入矩阵的有效性
  if (R.determinant() == 0.0)
  {
    throw std::runtime_error("R矩阵奇异，无法求解CARE");
  }

  Eigen::Matrix2d R_inv = R.inverse();

  // 初始化：选择一个稳定的初始反馈矩阵K0
  Eigen::Matrix2d K = Eigen::Matrix2d::Zero();  // 简单的零初始化
  Eigen::Matrix2d P = Q;                        // 初始P矩阵

  const int max_iter = 100;
  const double tolerance = 1e-8;

  for (int iter = 0; iter < max_iter; ++iter)
  {
    // 计算闭环系统矩阵
    Eigen::Matrix2d A_cl = A - B * R_inv * B.transpose() * P;

    // 检查A_cl是否稳定
    Eigen::EigenSolver<Eigen::Matrix2d> es(A_cl);
    bool is_stable = true;
    for (int i = 0; i < 2; ++i)
    {
      if (es.eigenvalues()[i].real() >= 0)
      {
        is_stable = false;
        break;
      }
    }

    if (!is_stable)
    {
      RCLCPP_WARN(this->get_logger(), "Newton-Kleinman迭代中A_cl不稳定，iter=%d",
                  iter);
      // 使用正则化
      A_cl -= 0.1 * Eigen::Matrix2d::Identity();
    }

    // 解Lyapunov方程: A_cl^T * P_new + P_new * A_cl = -Q - K^T * R * K
    Eigen::Matrix2d RHS = -(Q + K.transpose() * R * K);
    Eigen::Matrix2d P_new = solve_lyapunov_equation(A_cl, RHS);

    // 计算新的反馈增益
    Eigen::Matrix2d K_new = R_inv * B.transpose() * P_new;

    // 检查收敛性
    if ((P_new - P).norm() < tolerance && (K_new - K).norm() < tolerance)
    {
      RCLCPP_INFO(this->get_logger(), "Newton-Kleinman收敛，迭代次数: %d", iter);
      return P_new;
    }

    P = P_new;
    K = K_new;
  }

  RCLCPP_WARN(this->get_logger(), "Newton-Kleinman未收敛，使用最后结果");
  return P;
}

// 方法3: 简化的数值方法（适用于小规模问题）
Eigen::Matrix2d BalanceController::solve_are_simplified_numerical(
    const Eigen::Matrix2d& A, const Eigen::Matrix2d& B, const Eigen::Matrix2d& Q,
    const Eigen::Matrix2d& R)
{
  // 对于2x2系统，我们可以使用直接求解方法
  // 这个方法适用于小规模问题，计算快速但精度有限

  if (R.determinant() == 0.0)
  {
    throw std::runtime_error("R矩阵奇异，无法求解CARE");
  }

  Eigen::Matrix2d R_inv = R.inverse();
  Eigen::Matrix2d S = B * R_inv * B.transpose();

  // 使用固定点迭代的改进版本
  Eigen::Matrix2d P = Q;  // 初始猜测

  const int max_iter = 50;
  const double tolerance = 1e-8;
  double step_size = 0.1;  // 步长参数

  for (int iter = 0; iter < max_iter; ++iter)
  {
    // 计算CARE方程的右端
    Eigen::Matrix2d F = A.transpose() * P + P * A - P * S * P + Q;

    // 使用梯度下降的思想
    Eigen::Matrix2d P_new = P - step_size * F;

    // 确保P保持正定性
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(P_new);
    if (es.eigenvalues().minCoeff() <= 0)
    {
      // 如果P_new不正定，使用正则化
      P_new =
          P_new + (0.01 - es.eigenvalues().minCoeff()) * Eigen::Matrix2d::Identity();
    }

    // 检查收敛性
    if ((P_new - P).norm() < tolerance)
    {
      return P_new;
    }

    P = P_new;

    // 自适应步长
    if (iter > 10 && (iter % 10) == 0)
    {
      step_size *= 0.8;  // 减小步长
    }
  }

  return P;
}

// 辅助函数：解Lyapunov方程 A^T * X + X * A = Q
Eigen::Matrix2d BalanceController::solve_lyapunov_equation(const Eigen::Matrix2d& A,
                                                           const Eigen::Matrix2d& Q)
{
  // 对于2x2系统，可以直接求解
  // A^T * X + X * A = Q
  // 重新排列为线性方程组形式

  Eigen::Matrix4d M;
  M.setZero();

  // 构造Kronecker积形式: (I ⊗ A^T + A ⊗ I) * vec(X) = vec(Q)
  Eigen::Matrix2d I = Eigen::Matrix2d::Identity();
  Eigen::Matrix2d AT = A.transpose();

  // 手动构造Kronecker积
  M(0, 0) = AT(0, 0) + A(0, 0);
  M(0, 1) = AT(0, 1);
  M(0, 2) = A(0, 1);
  M(0, 3) = 0;

  M(1, 0) = AT(1, 0);
  M(1, 1) = AT(1, 1) + A(0, 0);
  M(1, 2) = 0;
  M(1, 3) = A(0, 1);

  M(2, 0) = A(1, 0);
  M(2, 1) = 0;
  M(2, 2) = AT(0, 0) + A(1, 1);
  M(2, 3) = AT(0, 1);

  M(3, 0) = 0;
  M(3, 1) = A(1, 0);
  M(3, 2) = AT(1, 0);
  M(3, 3) = AT(1, 1) + A(1, 1);

  // 将Q转换为向量
  Eigen::Vector4d q_vec;
  q_vec << Q(0, 0), Q(1, 0), Q(0, 1), Q(1, 1);

  // 解线性方程组
  Eigen::Vector4d x_vec = M.colPivHouseholderQr().solve(q_vec);

  // 重新构造矩阵
  Eigen::Matrix2d X;
  X(0, 0) = x_vec(0);
  X(1, 0) = x_vec(1);
  X(0, 1) = x_vec(2);
  X(1, 1) = x_vec(3);

  return X;
}

// =============== θ积分扩展状态LQR控制器 (离散版本) ===============
std::pair<double, double> BalanceController::theta_integral_lqr_discrete(const RobotState& state, double F_xf_PID, double dt)
{

//   RCLCPP_INFO_THROTTLE(
//     this->get_logger(), *get_clock(), 1000,
//     "LQR实际权重: Qdiag=[%.1f, %.1f, %.1f, %.6f], Rdiag=[%.3f, %.3f]",
//     config_.LQR_Q_THETA_INTEGRAL(0,0),
//     config_.LQR_Q_THETA_INTEGRAL(1,1),
//     config_.LQR_Q_THETA_INTEGRAL(2,2),
//     config_.LQR_Q_THETA_INTEGRAL(3,3),
//     config_.LQR_R_THETA_INTEGRAL(0,0),
//     config_.LQR_R_THETA_INTEGRAL(1,1));

  double u_now = state.u;
  double v_now = state.v;
  double r_now = state.r;
  double theta_now = state.theta;
  double p_now = state.p;
  double delta_now = state.delta;

  // 工作点参数 (, p0=0, u0, z0=0)
  double theta0 = config_.TARGET_THETA + phi_pi_controller(state, dt);  // 参考侧倾角
//   double theta0 = config_.TARGET_THETA;
  double p0 = 0.0;      // 参考侧倾角速度
  const double current_time = get_time_seconds();
  const double u0 = get_dynamic_target_speed(current_time);
  double z0 = 0.0;      // 参考θ积分值

  // 物理参数
  double C_alpha_f = config_.MODEL_C_ALPHA_F;
  double C_alpha_r = config_.MODEL_C_ALPHA_F;  // 假设前后轮侧偏刚度相同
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

  // 计算实时阻力项
  double F_drag = D * u_now * std::abs(u_now); // 使用实际速度计算阻力

  // 计算工作点的等效转向角 δ0
  // 防止低速时除零，使用max(0.1, u0²)而不是u0²
  double safe_u0_squared = std::max(0.1, u0 * u0);
  double delta_eq_ref = (C_alpha_f* (v_now + l_f * r_now) + C_alpha_r* (v_now - l_r * r_now)) / (safe_u0_squared * (C_alpha_f - F_drag / std::max(0.01, std::abs(u_now))));
  delta_eq_ref = BalanceController::clamp(delta_eq_ref, -config_.MAX_STEER, config_.MAX_STEER);
  double delta0 = delta_eq_ref;

  // 工作点的参考前轮驱动力 F_xf0
  double F_xf0 = F_drag / std::cos(delta_eq_ref) + F_xf_PID;

  // 根据图片构造4×4 A矩阵
  // 状态顺序: [θ, p, u, z]
  double S = h / I_xx;  // 简化符号

  // 计算A矩阵元素，使用实际速度而非参考速度以提高低速稳定性
  double A21 = S * M * g;  // SMg
  double A23 = S * (C_alpha_f * std::cos(delta0) * (v_now + l_f * r_now) +
             C_alpha_r * (v_now - l_r * r_now)) / safe_u0_squared;

  // 构造4×4 A矩阵
  Eigen::Matrix4d A_lqr_c = Eigen::Matrix4d::Zero();
  A_lqr_c << 0,   1,   0,    0,    // θ̇ = p
             A21, 0,   A23,  0,    // ṗ = ...
             0,   0,  -D/M,  0,    // u̇ = ...
             1,   0,   0,    0;    // ż = θ (θ的积分)

  // 根据图片构造4×2 B矩阵
  // 控制输入: [u1, u2] = [F_xf, δ]
  // 第一列：∂ẋ/∂F_xf
  double B11 = 0;
  double B21 = -S * std::sin(delta0);  // -S*sin(δ0)
  double B31 = std::cos(delta0) / M;   // cos(δ0)/M
  double B41 = 0;

  // 第二列：∂ẋ/∂δ
  double B12 = 0;
  // 根据图片中的完整公式：
  // B22 = S * (-F_xf0*cos(δ0) + C_αf/u0*(v+lf*r)*sin(δ0) + C_αf*(cos(δ0)-δ0*sin(δ0)))
  double term1_B22 = -F_xf0 * std::cos(delta0);
  double term2_B22 = C_alpha_f / std::max(0.1, std::abs(u_now)) * (v_now + l_f * r_now) * std::sin(delta0);
  double term3_B22 = C_alpha_f * (std::cos(delta0) - delta0 * std::sin(delta0));
  double B22 = S * (term1_B22 + term2_B22 + term3_B22);
  double B32 = -F_xf0 * std::sin(delta0) / M;
  double B42 = 0;

  Eigen::Matrix<double, 4, 2> B_lqr_c = Eigen::Matrix<double, 4, 2>::Zero();
  B_lqr_c << B11, B12,
             B21, B22,
             B31, B32,
             B41, B42;

  // === 离散化核心部分 ===
  try {
    // 1. 将连续系统 (A_c, B_c) 离散化为 (A_d, B_d)
    // 使用零阶保持(ZOH)方法进行离散化，类似于Python中的cont2discrete
    Eigen::Matrix4d A_d_exp = (A_lqr_c * dt).exp();  // 矩阵指数
    Eigen::Matrix4d A_d = A_d_exp;

    // 计算积分项用于B矩阵离散化
    Eigen::Matrix4d A_c_inv;
    double det = A_lqr_c.determinant();
    if (std::abs(det) > 1e-10) {
        A_c_inv = A_lqr_c.inverse();
    } else {
        // 如果A_c接近奇异，使用伪逆或近似方法
        A_c_inv = A_lqr_c.completeOrthogonalDecomposition().pseudoInverse();
    }

    Eigen::Matrix<double, 4, 2> B_d = A_c_inv * (A_d - Eigen::Matrix4d::Identity()) * B_lqr_c;

    // 2. 定义Q和R矩阵 (θ积分扩展状态)
    Eigen::Matrix4d Q_lqr = config_.LQR_Q_THETA_INTEGRAL;
    Eigen::Matrix2d R_lqr = config_.LQR_R_THETA_INTEGRAL;

    // 3. 使用离散时间代数里卡提方程求解器
    Eigen::Matrix4d P = solve_discrete_are(A_d, B_d, Q_lqr, R_lqr);

    // 4. 计算离散时间LQR增益
    Eigen::Matrix2d R_term = R_lqr + B_d.transpose() * P * B_d;
    Eigen::Matrix2d R_term_inv = R_term.inverse(); //矩阵求逆
    //control_states_.lqr_discrete_creep_K = R_term_inv * B_d.transpose() * P * A_d;
    control_states_.lqr_theta_integral_K = R_term_inv * (B_d.transpose() * P * A_d);
    control_states_.lqr_theta_integral_initialized = true;

  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Theta Integral LQR (Discrete) K 计算失败: %s", e.what());
    return std::make_pair(0.0, 0.0);
  }

  // 维护θ积分状态
  control_states_.theta_integral += theta_now * dt;

  // θ积分扩展状态偏差向量: x̃ = x - x0
  // 状态顺序: [θ, p, u, z]
  Eigen::Vector4d x_theta_integral_deviation;
  x_theta_integral_deviation << theta_now - theta0,        // θ - θ0
                                p_now - p0,                // p - p0
                                u_now - u0,                // u - u0
                                control_states_.theta_integral - z0; // z - z0 (θ积分偏差)

  // 离散时间LQR控制律: ũ = -K * x̃
  // 输出: [F_xf, δ]
  Eigen::Vector2d u_control = -control_states_.lqr_theta_integral_K * x_theta_integral_deviation;

  // 实际控制输出 = 工作点值 + 偏差量
  double F_xf_cmd = F_xf0 + u_control(0);
  double delta_cmd = delta0 + u_control(1);

  // 控制指令限幅
  double F_max = config_.MAX_TORQUE / config_.WHEEL_RADIUS;
  F_xf_cmd = BalanceController::clamp(F_xf_cmd, -F_max, F_max);
  delta_cmd = BalanceController::clamp(delta_cmd, -config_.MAX_STEER, config_.MAX_STEER);

  return std::make_pair(F_xf_cmd, delta_cmd);
}

// =============== θ-φ轻量状态LQR控制器 (离散版本) ===============
std::pair<double, double> BalanceController::theta_phi_lqr_light_discrete(
    const RobotState& state, double F_xf_PID, double dt)
{
//   RCLCPP_INFO_THROTTLE(
//   this->get_logger(), *get_clock(), 1000,
//   "LQR_LIGHT实际权重: Qdiag=[%.1f, %.1f, %.1f, %.1f], Rdiag=[%.3f]",
//   config_.LQR_Q_THETA_PHI_LIGHT(0,0),
//   config_.LQR_Q_THETA_PHI_LIGHT(1,1),
//   config_.LQR_Q_THETA_PHI_LIGHT(2,2),
//   config_.LQR_Q_THETA_PHI_LIGHT(3,3),
//   config_.LQR_R_THETA_INTEGRAL(0,0));


  const double u_now = state.u;
  const double v_now = state.v;
  const double r_now = state.r;
  const double theta_now = state.theta;
  const double p_now = state.p;
  const double phi_now = state.phi;

  // 工作点参数
  const double theta0 = config_.TARGET_THETA;
  const double p0 = 0.0;
  const double current_time = get_time_seconds();
  const double u0 = get_dynamic_target_speed(current_time);

  // 如果是第一次运行，记录当前航向角作为目标值
  const double phi0 = get_heading_reference(state);
  const double r0 = 0.0;

  RCLCPP_INFO_THROTTLE(
  this->get_logger(), *get_clock(), 1000,
  "phi0 = %.2f deg, phi_now = %.2f deg, theta0 = %.2f deg, u0 = %.1f m/s",
  phi0 * 180 / M_PI,
  phi_now * 180 / M_PI,
  theta0 * 180 / M_PI,
  u0);

  // 物理参数
  const double C_alpha_f = config_.MODEL_C_ALPHA_F;
  const double C_alpha_r = config_.MODEL_C_ALPHA_F;
  const double l_f = config_.MODEL_L_F;
  const double l_r = config_.MODEL_L_R;
  const double h = config_.MODEL_H;
  const double I_xx = config_.MODEL_I_XX;
  const double I_zz = config_.MODEL_I_ZZ;
  const double M = config_.MASS;
  const double g = config_.GRAVITY;

  // 阻力系数
  const double rho = 1.29;
  const double Cd = 0.65;
  const double A_frontal = 0.55;
  const double D = 0.5 * rho * Cd * A_frontal;

  // 工作点前馈项
  const double F_drag = D * u_now * std::abs(u_now);
  const double safe_u0_squared = std::max(0.1, u0 * u0);
  const double safe_u_now = std::max(0.01, std::abs(u_now));
  double delta_denominator =
      safe_u0_squared * (C_alpha_f - F_drag / safe_u_now);
  if (std::abs(delta_denominator) < 1e-6)
  {
    delta_denominator = (delta_denominator >= 0.0) ? 1e-6 : -1e-6;
  }

  double delta_eq_ref =
      (C_alpha_f * (v_now + l_f * r_now) + C_alpha_r * (v_now - l_r * r_now)) /
      delta_denominator;
  delta_eq_ref =
      BalanceController::clamp(delta_eq_ref, -config_.MAX_STEER, config_.MAX_STEER);
  const double delta0 = delta_eq_ref;

  double cos_delta0 = std::cos(delta_eq_ref);
  if (std::abs(cos_delta0) < 1e-3)
  {
    cos_delta0 = (cos_delta0 >= 0.0) ? 1e-3 : -1e-3;
  }
  const double F_xf_op = F_drag / cos_delta0 + F_xf_PID;

  // ===================== A矩阵 =====================
  // 状态顺序:[θ, p, φ, r]
  const double S = h / I_xx;
  const double A21 = S * M * g;
  const double safe_u_for_r = std::max(0.1, std::abs(u_now));
  const double A44 =
      (l_f * l_f * C_alpha_f + l_r * l_r * C_alpha_r) /
      (I_zz * safe_u_for_r);

  Eigen::Matrix4d A_lqr_c = Eigen::Matrix4d::Zero();
  A_lqr_c << 0, 1, 0, 0,
      A21, 0, 0, 0,
      0, 0, 0, 1,
      0, 0, 0, A44;

  // ===================== B矩阵 =====================
  // 控制输入: [δ]
  const double term1_B22 = -F_xf_op * std::cos(delta0);
  const double term2_B22 =
      C_alpha_f / std::max(0.1, std::abs(u_now)) * (v_now + l_f * r_now) * std::sin(delta0);
  const double term3_B22 = C_alpha_f * (std::cos(delta0) - delta0 * std::sin(delta0));
  const double B22 = S * (term1_B22 + term2_B22 + term3_B22);
  const double B42 = (l_f * C_alpha_f) / I_zz;

  Eigen::Matrix<double, 4, 1> B_lqr_c = Eigen::Matrix<double, 4, 1>::Zero();
  B_lqr_c << 0.0,
      B22,
      0.0,
      B42;

  const double u0_update_threshold = 0.10;
  const double theta0_update_threshold = 0.5 * M_PI / 180.0;
  const double phi0_update_threshold = 1.0 * M_PI / 180.0;
  const double k_max_hold_time_s = 0.2;

  bool need_update_k = !control_states_.lqr_theta_phi_light_initialized;
  if (!need_update_k)
  {
    const double du0 = std::abs(u0 - control_states_.last_u0_for_lqr_phi_light);
    const double dtheta0 =
        std::abs(theta0 - control_states_.last_theta0_for_lqr_phi_light);
    const double dphi0 = std::abs(
        normalize_angle(phi0 - control_states_.last_phi0_for_lqr_phi_light));
    const bool periodic_refresh =
        control_states_.last_lqr_phi_light_update_time < 0.0 ||
        (control_states_.sim_time - control_states_.last_lqr_phi_light_update_time) >=
            k_max_hold_time_s;

    need_update_k = (du0 > u0_update_threshold) ||
                    (dtheta0 > theta0_update_threshold) ||
                    (dphi0 > phi0_update_threshold) || periodic_refresh;
  }

  if (need_update_k)
  {
    const bool had_previous_k = control_states_.lqr_theta_phi_light_initialized;
    try
    {
      Eigen::Matrix4d A_d = (A_lqr_c * dt).exp();
      Eigen::Matrix4d A_c_inv;

      const double det = A_lqr_c.determinant();
      if (std::abs(det) > 1e-10)
      {
        A_c_inv = A_lqr_c.inverse();
      }
      else
      {
        A_c_inv = A_lqr_c.completeOrthogonalDecomposition().pseudoInverse();
      }

      Eigen::Matrix<double, 4, 1> B_d =
          A_c_inv * (A_d - Eigen::Matrix4d::Identity()) * B_lqr_c;

      const Eigen::Matrix4d Q_lqr = config_.LQR_Q_THETA_PHI_LIGHT;
      const Eigen::Matrix<double, 1, 1> R_lqr = config_.LQR_R_THETA_PHI_LIGHT;

      const Eigen::Matrix4d P = solve_discrete_are(A_d, B_d, Q_lqr, R_lqr);

      Eigen::Matrix<double, 1, 1> R_term = R_lqr + B_d.transpose() * P * B_d;
      if (std::abs(R_term(0, 0)) < 1e-10)
      {
        R_term(0, 0) += 1e-8;
      }
      control_states_.lqr_theta_phi_light_K =
          R_term.inverse() * (B_d.transpose() * P * A_d);
      control_states_.lqr_theta_phi_light_initialized = true;
      control_states_.last_u0_for_lqr_phi_light = u0;
      control_states_.last_theta0_for_lqr_phi_light = theta0;
      control_states_.last_phi0_for_lqr_phi_light = phi0;
      control_states_.last_lqr_phi_light_update_time = control_states_.sim_time;
    }
    catch (const std::exception& e)
    {
      if (!had_previous_k)
      {
        RCLCPP_ERROR(this->get_logger(), "Theta Phi Light LQR K 初始化失败: %s",
                     e.what());
        return std::make_pair(0.0, 0.0);
      }

      RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 5000,
                           "Theta Phi Light LQR K 重算失败(%s)，继续使用上一时刻K",
                           e.what());
    }
  }

  const double phi_error = normalize_angle(phi0 - normalize_angle(phi_now));
  const double r_error = r0 - r_now;

  // 状态偏差向量: x̃ = x - x0, 顺序 [θ, p, φ, r]
  Eigen::Matrix<double, 4, 1> x_deviation;
  x_deviation << theta_now - theta0,
      p_now - p0,
      phi_error,
      r_error;

  const Eigen::Matrix<double, 1, 1> u_control =
      -control_states_.lqr_theta_phi_light_K * x_deviation;

  double F_xf_cmd = F_xf_PID;
  double delta_cmd = delta0 + u_control(0, 0);

  const double F_max = config_.MAX_TORQUE / config_.WHEEL_RADIUS;
  F_xf_cmd = BalanceController::clamp(F_xf_cmd, -F_max, F_max);
  delta_cmd = BalanceController::clamp(delta_cmd, -config_.MAX_STEER, config_.MAX_STEER);

  RCLCPP_INFO_THROTTLE(
      this->get_logger(), *get_clock(), 2000,
      "LQR_THETA_PHI_LIGHT: theta_ref=%.2fdeg, phi_ref=%.2fdeg, phi_err=%.2fdeg",
      theta0 * 180.0 / M_PI, phi0 * 180.0 / M_PI, phi_error * 180.0 / M_PI);

  return std::make_pair(F_xf_cmd, delta_cmd);
}

// =============== 带theta积分的MPC控制器 ===============
std::pair<double, double> BalanceController::theta_integral_mpc_discrete(
  const RobotState& state, double F_xf_PID, double dt)
{
// 以下为核心算法（与仿真逻辑一致，变量名按实车调整）
double u_now = state.u;
constexpr double v_now = 0.0;  // External vy is observation-only.
double r_now = state.r;
double theta_now = state.theta;
double p_now = state.p;
double delta_now = state.delta;

// 工作点参数
double theta0 = config_.TARGET_THETA;
double p0 = 0.0;
// 使用动态目标速度
double current_time = get_time_seconds();
double u0 = get_dynamic_target_speed(current_time);
double speed_ratio = u0 / 2.0;
speed_ratio = clamp(speed_ratio, 0.4, 1.5);
double z0 = 0.0;

// 物理参数（使用实车配置）
double C_alpha_f = config_.MODEL_C_ALPHA_F;
double C_alpha_r = config_.MODEL_C_ALPHA_F;  // 假设前后侧偏刚度相同
double l_f = config_.MODEL_L_F;
double l_r = config_.MODEL_L_R;
double h = config_.MODEL_H;
double I_xx = config_.MODEL_I_XX;
double M = config_.MASS;
double g = config_.GRAVITY;

// 阻力系数（实车可能需要重新标定）
double rho = 1.29;
double Cd = 0.65;
double A_frontal = 0.55;
double D = 0.5 * rho * Cd * A_frontal;

// 计算实时阻力项
double F_drag = D * u_now * std::abs(u_now);

// 计算工作点的等效转向角 δ0
double safe_u0_squared = std::max(0.1, u0 * u0);

double delta_eq_ref =
    (C_alpha_f * (v_now + l_f * r_now) + C_alpha_r * (v_now - l_r * r_now)) /
    (safe_u0_squared * (C_alpha_f - F_drag / std::max(0.01, std::abs(u0))));

delta_eq_ref = BalanceController::clamp(delta_eq_ref, -config_.MAX_STEER, config_.MAX_STEER);

double delta0 = delta_eq_ref;

// 工作点的参考前轮驱动力 F_xf0
double F_xf0 = F_drag / std::cos(delta_eq_ref) + F_xf_PID;


// 构造状态空间矩阵
// 状态顺序: [Z, theta, p, u]
// 控制输入顺序: [delta, F_xf]
double S = h / I_xx;
double A21 = S * M * g;
double A23 = S * (C_alpha_f * std::cos(delta0) * (v_now + l_f * r_now) +
                  C_alpha_r * (v_now - l_r * r_now)) / safe_u0_squared;

// 连续时间A矩阵 - 状态顺序: [Z, theta, p, u]
Eigen::Matrix4d A_c = Eigen::Matrix4d::Zero();
A_c << 0, 1, 0, 0,        // Ż = theta
       0, 0, 1, 0,        // theta_dot = p
       0, A21, 0, A23,    // p_dot = ...
       0, 0, 0, -D / M;   // u_dot = ...

// 连续时间B矩阵 - 控制输入顺序: [delta, F_xf]
// 状态顺序: [Z, theta, p, u]
// 第0行 (Z): 不受控制输入影响
double B01 = 0;  // ∂(Ż)/∂delta
double B02 = 0;  // ∂(Ż)/∂F_xf

// 第1行 (theta): 不受控制输入影响
double B11 = 0;  // ∂(theta_dot)/∂delta
double B12 = 0;  // ∂(theta_dot)/∂F_xf

// 第2行 (p): 受控制输入影响
// ∂(p_dot)/∂delta
double term1_B21 = -F_xf0 * std::cos(delta0);
double term2_B21 = C_alpha_f / std::max(0.1, std::abs(u0)) * (v_now + l_f * r_now) *
                   std::sin(delta0);
double term3_B21 = C_alpha_f * (std::cos(delta0) - delta0 * std::sin(delta0));
double B21 = S * (term1_B21 + term2_B21 + term3_B21);
// ∂(p_dot)/∂F_xf
double B22 = -S * std::sin(delta0);

// 第3行 (u): 受控制输入影响
double B31 = -F_xf0 * std::sin(delta0) / M;  // ∂(u_dot)/∂delta
double B32 = std::cos(delta0) / M;           // ∂(u_dot)/∂F_xf

Eigen::Matrix<double, 4, 2> B_c = Eigen::Matrix<double, 4, 2>::Zero();
B_c << B01, B02,
       B11, B12,
       B21, B22,
       B31, B32;

// 离散化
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

// MPC参数
int N_mpc = config_.MPC_PREDICTION_HORIZON;
int M_mpc = config_.MPC_CONTROL_HORIZON;
Eigen::Matrix4d Q_mpc = config_.MPC_Q_THETA_INTEGRAL;
Eigen::Matrix2d R_mpc = config_.MPC_R_THETA_INTEGRAL;
Eigen::Matrix2d Rd_mpc = config_.MPC_RD_THETA_INTEGRAL;

// 维护θ积分状态（带死区）
// 只有当theta超出死区范围时才累积积分，避免小角度时的积分饱和
if (std::abs(theta_now) > config_.THETA_INTEGRAL_DEADZONE)
{
  control_states_.theta_integral += theta_now * dt;
}

// 当前状态偏差 - 状态顺序: [Z, theta, p, u]
Eigen::Vector4d x_deviation;
x_deviation << control_states_.theta_integral - z0,  // Z - z0 (θ积分偏差)
               theta_now - theta0,                   // theta - theta0
               p_now - p0,                           // p - p0
               u_now - u0;                           // u - u0

// 初始化上一时刻控制输入
if (!control_states_.mpc_initialized)
{
  control_states_.mpc_last_control_input << 0.0, 0.0;
  control_states_.mpc_initialized = true;
}

// 构造MPC优化问题的二次规划矩阵
// 目标函数: J = Σ(x'Qx + u'Ru + Δu'RdΔu)
// 预测模型: x(k+1) = A_d*x(k) + B_d*u(k)

// 计算矩阵维度
const int state_dim = 4;
const int control_dim = 2;
const int pred_state_dim = state_dim * N_mpc;
const int pred_control_dim = control_dim * M_mpc;

// 构造预测矩阵 Φ 和 Θ
// X = Φ*x(0) + Θ*U
// 其中 X = [x(1); x(2); ...; x(N)]
//      U = [u(0); u(1); ...; u(M-1); u(M-1); ...; u(M-1)]

Eigen::MatrixXd Phi(pred_state_dim, state_dim);
Eigen::MatrixXd Theta(pred_state_dim, pred_control_dim);
Phi.setZero();
Theta.setZero();

// 构造Φ矩阵
Eigen::Matrix4d A_power = A_d;
for (int i = 0; i < N_mpc; ++i)
{
  Phi.block<4, 4>(i * state_dim, 0) = A_power;
  A_power = A_power * A_d;
}

// 构造Θ矩阵
// 理论：x(k) = A^k*x(0) + Σ(j=0 to k-1) A^(k-1-j)*B*u(j)
// 当 M < N 时，u(M), u(M+1), ..., u(N-1) = u(M-1)
for (int i = 0; i < N_mpc; ++i)
{
  // 对于前M列，正常填充 A^(i-j)*B
  for (int j = 0; j <= std::min(i, M_mpc - 1); ++j)
  {
    // 计算 A^(i-j) * B
    Eigen::Matrix4d A_power = Eigen::Matrix4d::Identity();
    for (int k = 0; k < (i - j); ++k)
    {
      A_power = A_power * A_d;
    }
    Theta.block<4, 2>(i * state_dim, j * control_dim) = A_power * B_d;
  }

  // 对于 i >= M 的行，需要累加后续控制输入的影响到最后一列
  // 因为 u(M), u(M+1), ..., u(i) 都等于 u(M-1)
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

// 构造权重矩阵
Eigen::MatrixXd Q_bar(pred_state_dim, pred_state_dim);
Q_bar.setZero();
for (int i = 0; i < N_mpc; ++i)
{
  Q_bar.block<4, 4>(i * state_dim, i * state_dim) = Q_mpc;
}

Eigen::MatrixXd R_bar(pred_control_dim, pred_control_dim);
R_bar.setZero();
for (int i = 0; i < M_mpc; ++i)
{
  R_bar.block<2, 2>(i * control_dim, i * control_dim) = R_mpc;
}

// 构造控制增量权重矩阵
Eigen::MatrixXd Rd_bar(pred_control_dim, pred_control_dim);
Rd_bar.setZero();
for (int i = 0; i < M_mpc; ++i)
{
  Rd_bar.block<2, 2>(i * control_dim, i * control_dim) = Rd_mpc;
}

// 构造控制增量矩阵 C_du
// ΔU = C_du * U - E_du * u(k-1)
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

// f = Θ'*Q_bar*Φ*x(0) - C_du'*Rd_bar*E_du*u(k-1)
Eigen::VectorXd f = Theta.transpose() * Q_bar * Phi * x_deviation -
                    C_du.transpose() * Rd_bar * E_du * control_states_.mpc_last_control_input;

// 求解二次规划问题（简化版本：无约束QP）
// U_opt = -H^(-1) * f
Eigen::VectorXd U_opt(pred_control_dim);

// 使用LU分解求解
Eigen::MatrixXd H_reg = H + 1e-6 * Eigen::MatrixXd::Identity(pred_control_dim, pred_control_dim);  // 正则化
U_opt = -H_reg.lu().solve(f);

// 提取第一个控制输入（MPC的滚动时域策略）
// 控制输入顺序: [delta, F_xf]
Eigen::Vector2d u_control = U_opt.segment<2>(0);

// 更新上一时刻控制输入
control_states_.mpc_last_control_input = u_control;

// 实际控制输出 = 工作点值 + 偏差量
// u_control(0) 是 delta 的偏差量
// u_control(1) 是 F_xf 的偏差量
double delta_cmd = delta0 + u_control(0);
double F_xf_cmd = F_xf0 + u_control(1);

// 控制指令限幅（使用实车配置参数）
double F_max = config_.MAX_TORQUE / config_.WHEEL_RADIUS;
F_xf_cmd = clamp(F_xf_cmd, -F_max, F_max);
delta_cmd = clamp(delta_cmd, -config_.MAX_STEER, config_.MAX_STEER);

// RCLCPP_DEBUG
// ================== 新增：delta 一阶低通滤波 ==================
  double alpha = config_.DELTA_LPF_ALPHA;
  if (!control_states_.delta_lpf_initialized)
  {
    // 第一次直接赋值，防止突变
    control_states_.delta_cmd_lpf = delta_cmd;
    control_states_.delta_lpf_initialized = true;
  }
  else
  {
    control_states_.delta_cmd_lpf =
        alpha * delta_cmd +
        (1.0 - alpha) * control_states_.delta_cmd_lpf;
  } // 用滤波后的 delta
   delta_cmd = control_states_.delta_cmd_lpf;


return {F_xf_cmd, delta_cmd};
}
// =============== 单输入F-LQR蠕动控制器 ===============
std::pair<double, double> BalanceController::single_input_f_lqr_creep_controller(const RobotState& state, double dt)
{
  double u_now = state.u;
  double v_now = state.v;
  double r_now = state.r;
  double theta_now = state.theta;
  double p_now = state.p;
  double delta_now = state.delta;

  // 从配置中获取参数
  double delta_0 = config_.SINGLE_INPUT_F_LQR_DELTA_BIAS;  // 基线转向角偏置 δ0
  double ks = config_.SINGLE_INPUT_F_LQR_SLOW_STEER_KS;    // 慢舵角环增益 ks
  double ksp = config_.SINGLE_INPUT_F_LQR_SLOW_STEER_KSP;  // 慢舵角环微分增益 ksp
  double u_ref = config_.SINGLE_INPUT_F_LQR_TARGET_SPEED;  // 目标速度 u_ref
  double cd = config_.SINGLE_INPUT_F_LQR_DRAG_COEFF;       // 阻力系数 cd
  double target_theta_now = config_.target_theta_now_data;
  double l_f = config_.MODEL_L_F;
  double l_r = config_.MODEL_L_R;

  // 物理参数
  double h = config_.MODEL_H;
  double I_xx = config_.MODEL_I_XX;
  double M = config_.MASS;
  double g = config_.GRAVITY;
  double C_alpha_f = config_.MODEL_C_ALPHA_F;
  double C_alpha_r = config_.MODEL_C_ALPHA_F;


  // ================= 新增：判断是否需要重新计算 LQR 增益 =================
  bool need_recalc = false;

  if (!control_states_.is_lqr_k_valid) {
      need_recalc = true;
  } else {
      // // 检查关键参数是否发生显著变化
      // // 这里假设 A/B 矩阵主要受速度 u_now 和 工作点 delta_0 影响
      // // 如果你的模型还强依赖 theta 或其他变量，请在此处添加判断
      // if (std::abs(u_now - control_states_.last_u_for_k_calc) > K_CALC_THRESHOLD_U ||
      //     std::abs(delta_0 - control_states_.last_delta_bias_for_k_calc) > K_CALC_THRESHOLD_DELTA) {
           need_recalc = false;
      // }
  }
  Eigen::RowVector4d K_lqr;

  // // 计算工作点的参考前轮驱动力 F_xf0
  // double F_xf0 = cd * u_ref / std::cos(delta_0);  // 根据阻力模型计算参考驱动力

  // 1. 慢舵角环计算前轮转向角
  // δ(t) = δ0 - ks*θ - ksp*p (低带宽，δ0可慢自适应)
  double delta_cmd = delta_0; //+ ks * theta_now + ksp * p_now;
  //double delta_cmd = delta_0;

  // 限幅处理
  delta_cmd = clamp(delta_cmd, -config_.MAX_STEER, config_.MAX_STEER);
  if (need_recalc) {
        double safe_u = 0.0;
        if(std::abs(u_now) > 0.1)
        {
          safe_u = u_now;
        }
        else if(u_now >= 0)
        {
          safe_u = 0.1;
        }
        else
        {
          safe_u = -0.1;
        }
        double dF_yf_dFxf = 0.0;
        if (std::abs(safe_u) > 0.1)
        {
          double dalpha_f_du = (v_now + l_f * r_now) / (safe_u * safe_u);
          double du_dFxf = std::cos(delta_cmd) / M * dt;  //前轮
          // double dalpha_f_du = (- v_now + l_r * r_now) / (safe_u * safe_u) ;
          // double du_dFxf = 1.0 / M * dt;  //后轮
          dF_yf_dFxf = C_alpha_f * dalpha_f_du * du_dFxf;
        }
  double A23_ = (h / I_xx  * (C_alpha_f * std::cos(delta_cmd) * (v_now + l_f * r_now) +
             C_alpha_r * (v_now - l_r * r_now)) / (safe_u * safe_u ) ) ;
  double A44_ = C_alpha_r * (v_now - l_r * r_now) / (safe_u * safe_u ) ;
  // 侧向力对控制输入的贡献
  double lateral_control_contribution = h * std::cos(delta_cmd) * dF_yf_dFxf / I_xx;//前轮
  // double lateral_control_contribution = h * dF_yf_dFxf / I_xx;

  //- C_alpha_f * l_f * h * std::cos(delta_cmd)/I_xx，，+ lateral_control_contribution
  double A21 =  C_alpha_f * std::cos(delta_cmd) / safe_u * (v_now + l_f * r_now) +
              C_alpha_r * (v_now - l_r * r_now) / safe_u  ;
  //A矩阵
  Eigen::Matrix4d A_lqr_c = Eigen::Matrix4d::Zero();
  //+ h / I_xx * A21 * std::sin(target_theta_now),0,0,A23_
  //- C_alpha_f * l_f * h * std::cos(delta_cmd)/I_xx
  //M*g*h/I_xx - A21 * std::sin(target_theta_now) * h / I_xx, 0,   0,  -A23_ ,
  //最新
  // A_lqr_c << 0,   1,   0,   0,
  //            M*g*h/I_xx - A21 * std::sin(target_theta_now) * h / I_xx, 0,   0,  -A23_ ,  // 重力恢复力矩项
  //            0,   0,   0,    1,        // 速度项
  //            0,   0,   0,    A44_  / M ;                    // 位置

  //old
  // A_lqr_c << 0,   1,   0,   0,
  //            M*g*h/I_xx - C_alpha_f * l_f * h * std::cos(delta_cmd)/I_xx, 0,   0,   0,  // 重力恢复力矩项
  //            0,   0,   0,  1,        // 位置项
  //            0,   0,   0,    -cd/M;        // 速度积分项

  //- C_alpha_f * l_f * h * std::cos(delta_cmd)/I_xx - C_alpha_r * l_r * h / I_xx
  //力的积分
  A_lqr_c << 0,   1,   0,   0,
             M*g*h/I_xx , 0,   0,   0,  // 重力恢复力矩项
             0,   0,   0,  0,        // 速度项
             0,   0,   0,  -cd/M;        // 速度误差积分项

  // //力的微分
  // A_lqr_c << 0,   1,   0,   0,
  //            M*g*h/I_xx , 0,   -h * std::sin(delta_cmd) / I_xx,   0,  // 重力恢复力矩项
  //            0,   0,   0,  0,        // 速度项
  //            0,   0,   std::cos(delta_cmd) / M,  -cd/M;        // 速度误差积分项

  // B矩阵 (4×1) - 单输入F_xf
  Eigen::Matrix<double, 4, 1> B_lqr_c = Eigen::Matrix<double, 4, 1>::Zero();
  //new
  // B_lqr_c(0, 0) = 0;                                    // θ̇ 不直接受F_xf影响
  // B_lqr_c(1, 0) = 0 + lateral_control_contribution;      // ṗ = h/I_xx * (-F_xf*sin(δ))中的F_xf项
  // B_lqr_c(2, 0) = 0;                                          // u̇ = 1/M * (F_xf*cos(δ))中的F_xf项
  // B_lqr_c(3, 0) = 1.0 / M;                                    // ż 不直接受F_xf影响
  //old
  // B_lqr_c(0, 0) = 0;                                    // θ̇ 不直接受F_xf影响
  // B_lqr_c(1, 0) = - h * std::sin(delta_cmd) / I_xx + lateral_control_contribution;      // ṗ = h/I_xx * (-F_xf*sin(δ))中的F_xf项
  // B_lqr_c(2, 0) = 0;              // u̇ = 1/M * (F_xf*cos(δ))中的F_xf项
  // B_lqr_c(3, 0) = std::cos(delta_cmd) / M;                                    // ż 不直接受F_xf影响
  //力的积分
  B_lqr_c(0, 0) = 0;                                    // θ̇ 不直接受F_xf影响
  B_lqr_c(1, 0) = - h * std::sin(delta_cmd) / I_xx;      // ṗ = h/I_xx * (-F_xf*sin(δ))中的F_xf项
  B_lqr_c(2, 0) = 1.0;              // u̇ = 1/M * (F_xf*cos(δ))中的F_xf项
  B_lqr_c(3, 0) = std::cos(delta_cmd) / M;                                    // ż 不直接受F_xf影响
  //B_lqr_c(3, 0) = 1.0 / M;

  // //力的微分
  // B_lqr_c(0, 0) = 0.0;                                    // θ̇ 不直接受F_xf影响
  // B_lqr_c(1, 0) = 0.0;      // ṗ = h/I_xx * (-F_xf*sin(δ))中的F_xf项
  // B_lqr_c(2, 0) = 1.0;              // u̇ = 1/M * (F_xf*cos(δ))中的F_xf项
  // B_lqr_c(3, 0) = 0.0;

  // === 离散化核心部分 ===
  try {
    // 1. 将连续系统 (A_c, B_c) 离散化为 (A_d, B_d)
    // 使用零阶保持(ZOH)方法进行离散化，类似于Python中的cont2discrete
    Eigen::Matrix4d A_d_exp = (A_lqr_c * dt).exp();  // 矩阵指数
    Eigen::Matrix4d A_d = A_d_exp;

    // 计算积分项用于B矩阵离散化
    Eigen::Matrix4d A_c_inv;
    double det = A_lqr_c.determinant();
    if (std::abs(det) > 1e-10) {
        A_c_inv = A_lqr_c.inverse();
    } else {
        // 如果A_c接近奇异，使用伪逆或近似方法
        A_c_inv = A_lqr_c.completeOrthogonalDecomposition().pseudoInverse();
    }

    Eigen::Matrix<double, 4, 1> B_d = A_c_inv * (A_d - Eigen::Matrix4d::Identity()) * B_lqr_c;

    // 2. 定义Q和R矩阵 (单输入F-LQR蠕动控制)
    Eigen::Matrix4d Q_lqr = config_.SINGLE_INPUT_F_LQR_Q;  // 对应 [θ, p, u, z]
    Eigen::Matrix<double,1,1> R_lqr = Eigen::Matrix<double,1,1>::Zero();
    R_lqr(0, 0) = config_.SINGLE_INPUT_F_LQR_R;        // F_xf权重

    // 3. 使用离散时间代数里卡提方程求解器
    Eigen::Matrix4d P = solve_discrete_are(A_d, B_d, Q_lqr, R_lqr);

    // 4. 计算离散时间LQR增益
    // 修正为与Python版本相同的公式
    Eigen::Matrix<double,1,1> R_term = R_lqr + B_d.transpose() * P * B_d;
    Eigen::Matrix<double, 1, 4> K_temp = (B_d.transpose() * P * A_d);
    control_states_.lqr_single_input_creep_K = R_term.inverse() * K_temp;
    control_states_.lqr_single_input_creep_initialized = true;
    control_states_.cached_lqr_k_single_input = control_states_.lqr_single_input_creep_K;
    K_lqr = control_states_.cached_lqr_k_single_input;
    //定值k
    control_states_.is_lqr_k_valid = true;

  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Single Input F-LQR Creep Controller K 计算失败: %s", e.what());
    if (control_states_.is_lqr_k_valid) {
              K_lqr = control_states_.cached_lqr_k_single_input;
    }else {
    return std::make_pair(0.0, delta_cmd);
    }
  }

  }
  else {
      // 直接使用缓存的增益
      K_lqr = control_states_.cached_lqr_k_single_input;
  }

  // 后驱模式下，离心效应不应直接伪装成前轮驱动力补偿。
  // 使用 a_y = u*r 估计横向加速度，并转换为侧倾角参考前馈。
  double theta_ref = target_theta_now;
  if (config_.CENTRIFUGAL_COMPENSATION_ENABLED &&
      std::abs(u_now) > config_.CENTRIFUGAL_COMPENSATION_MIN_SPEED_MPS &&
      std::isfinite(u_now) && std::isfinite(r_now))
  {
    const double max_roll_ff =
        config_.CENTRIFUGAL_COMPENSATION_MAX_ROLL_DEG * kDegToRad;
    const double raw_roll_ff = config_.CENTRIFUGAL_COMPENSATION_SIGN *
        std::atan2(u_now * r_now, config_.GRAVITY);
    const double limited_roll_ff = std::clamp(raw_roll_ff, -max_roll_ff, max_roll_ff);
    const double tau = config_.CENTRIFUGAL_COMPENSATION_FILTER_TAU_SEC;
    const double alpha = tau > 1e-6 ? std::clamp(dt / (tau + dt), 0.0, 1.0) : 1.0;
    control_states_.centrifugal_roll_ff_filtered +=
        alpha * (limited_roll_ff - control_states_.centrifugal_roll_ff_filtered);
    theta_ref += config_.CENTRIFUGAL_COMPENSATION_GAIN *
        control_states_.centrifugal_roll_ff_filtered;
  }
  else
  {
    control_states_.centrifugal_roll_ff_filtered = 0.0;
  }

  Eigen::Vector4d x_single_input_deviation;
  x_single_input_deviation << theta_now - theta_ref ,   //弧度
                              p_now - 0.0,                     // p - p0 (目标侧倾角速度为0)
                              //x_now - 0.0,
                              control_states_.F_xf_integral - 0.0,
                              //control_states_.F_xf_prev - 0.0,
                              u_now - u_ref;                   // 速度误差

  // 离散时间LQR控制律: u = -K * x̃
  // 输出: [F_xf, δ] (双输入)
   double control_input = (- K_lqr * x_single_input_deviation)(0);

  // 提取控制输出
  double F_xf_lqr = control_input;

  // 实际控制输出由 LQR 统一计算，离心效应已经通过 theta_ref 前馈进入误差。
  double F_xf_cmd = F_xf_lqr;
  //double F_xf_cmd =  control_states_.F_xf_prev + F_xf_lqr * dt;
  double delta_cmd_final = delta_cmd;
  if (F_xf_cmd < 0.0) {
    F_xf_cmd *= config_.SINGLE_INPUT_F_LQR_REVERSE_FORCE_SCALE;
  }

  // 控制指令限幅
  double F_max = config_.MAX_TORQUE / config_.WHEEL_RADIUS;
  F_xf_cmd = std::clamp(F_xf_cmd, -F_max, F_max);
  delta_cmd_final = std::clamp(delta_cmd_final, -config_.MAX_STEER, config_.MAX_STEER);
  //力的积分
  control_states_.F_xf_integral += F_xf_cmd * dt;
  control_states_.F_xf_integral = BalanceController::clamp(
    control_states_.F_xf_integral, -config_.MAX_STEER, config_.MAX_STEER);
  //力的微分更新
  control_states_.F_xf_prev = F_xf_cmd;
  double F_xf_cmd_1 = std::clamp(F_xf_cmd / std::cos(delta_cmd), -F_max, F_max);
  return std::make_pair( F_xf_cmd_1, delta_cmd_final);
}
// =============== 单输入F-LQR蠕动mpc控制器 ===============
std::pair<double, double> BalanceController::single_input_f_lqr_creep_controller_MPC(const RobotState& state, double dt)
{
  double u_now = state.u;
  constexpr double v_now = 0.0;  // External vy is observation-only.
  double r_now = state.r;
  double theta_now = state.theta;
  double p_now = state.p;
  double delta_now = state.delta;

  // 从配置中获取参数
  double delta_0 = config_.SINGLE_INPUT_F_LQR_DELTA_BIAS;  // 基线转向角偏置 δ0
  double ks = config_.SINGLE_INPUT_F_LQR_SLOW_STEER_KS;    // 慢舵角环增益 ks
  double ksp = config_.SINGLE_INPUT_F_LQR_SLOW_STEER_KSP;  // 慢舵角环微分增益 ksp
  double u_ref = config_.SINGLE_INPUT_F_LQR_TARGET_SPEED;  // 目标速度 u_ref
  double cd = config_.SINGLE_INPUT_F_LQR_DRAG_COEFF;       // 阻力系数 cd
  double target_theta_now = config_.target_theta_now_data;
  double l_f = config_.MODEL_L_F;

  // 物理参数
  double h = config_.MODEL_H;
  double I_xx = config_.MODEL_I_XX;
  double M = config_.MASS;
  double g = config_.GRAVITY;
  double C_alpha_f = config_.MODEL_C_ALPHA_F;

  // 1. 慢舵角环计算前轮转向角
  // δ(t) = δ0 - ks*θ - ksp*p (低带宽，δ0可慢自适应)
  double delta_cmd = delta_0 + ks * theta_now + ksp * p_now;
  //double delta_cmd = delta_0;

  // 限幅处理
  delta_cmd = BalanceController::clamp(delta_cmd, -config_.MAX_STEER, config_.MAX_STEER);

  // 2. 根据图片构造4×4 A矩阵
  // 状态顺序: [θ, p, u, z]，其中 z = ∫(u-u_ref)dt
  Eigen::Matrix4d A_lqr_c = Eigen::Matrix4d::Zero();
  A_lqr_c << 0,   1,   0,   0,
             M*g*h/I_xx - C_alpha_f * l_f * h * std::cos(delta_cmd)/I_xx, 0,   0,   0,  // 重力恢复力矩项
             0,   0,  -cd/M, 0,        // 阻力项
             0,   0,   1,    0;        // 速度误差积分项

  double safe_u = (std::abs(u_now) > 0.1) ? u_now : 0.1;
  double alpha_f = delta_cmd - (v_now + l_f * r_now) / safe_u;
  double dF_yf_dFxf = 0.0;
  if (std::abs(safe_u) > 0.1)
  {
    // ∂F_yf/∂F_xf = C_αf * [∂/∂F_xf(-(v + l_f * r)/u)]
    //             ≈ C_αf * [(v + l_f * r)/u²] * (∂u/∂F_xf)
    // ∂u/∂F_xf ≈ (cosδ/M) * Δt（离散时间）
    double dalpha_f_du = (v_now + l_f * r_now) / (safe_u * safe_u);
    double du_dFxf = std::cos(delta_cmd) / M * dt;  // 离散时间导数
    dF_yf_dFxf = C_alpha_f * dalpha_f_du * du_dFxf;
  }
  // 侧向力对控制输入的贡献
  double lateral_control_contribution = h * std::cos(delta_cmd) * dF_yf_dFxf / I_xx;

  // B矩阵 (4×1) - 单输入[F_xf]
  Eigen::Matrix<double, 4, 1> B_lqr_c = Eigen::Matrix<double, 4, 1>::Zero();
  // 第一列：∂ẋ/∂F_xf
  B_lqr_c(0, 0) = 0;                                    // θ̇ 不直接受F_xf影响
  B_lqr_c(1, 0) = -h * std::sin(delta_cmd) / I_xx + lateral_control_contribution;      // ṗ = h/I_xx * (-F_xf*sin(δ))中的F_xf项
  B_lqr_c(2, 0) = std::cos(delta_cmd) / M;              // u̇ = 1/M * (F_xf*cos(δ))中的F_xf项
  B_lqr_c(3, 0) = 0;                                    // ż 不直接受F_xf影响

  // === 离散化核心部分 ===
  Eigen::Matrix4d A_d_exp = (A_lqr_c * dt).exp();  // 矩阵指数
  Eigen::Matrix4d A_d = A_d_exp;

  // 计算积分项用于B矩阵离散化
  Eigen::Matrix4d A_c_inv;
  double det = A_lqr_c.determinant();
  if (std::abs(det) > 1e-10) {
      A_c_inv = A_lqr_c.inverse();
  } else {
      // 如果A_c接近奇异，使用伪逆或近似方法
      A_c_inv = A_lqr_c.completeOrthogonalDecomposition().pseudoInverse();
  }

  Eigen::Matrix<double, 4, 1> B_d = A_c_inv * (A_d - Eigen::Matrix4d::Identity()) * B_lqr_c;

  // MPC参数
  int N_mpc = config_.MPC_PREDICTION_HORIZON_input;
  int M_mpc = config_.MPC_CONTROL_HORIZON_input;
  Eigen::Matrix4d Q_mpc = config_.MPC_Q_SINGLE_INPUT;
  Eigen::Matrix<double,1,1> R_mpc = Eigen::Matrix<double,1,1>::Zero();
  R_mpc(0, 0) = config_.SINGLE_INPUT_F_MPC_R;
  Eigen::Matrix<double,1,1> Rd_mpc = Eigen::Matrix<double,1,1>::Zero();
  Rd_mpc(0, 0) = config_.SINGLE_INPUT_F_MPC_Rd;

  // 当前状态偏差 - 状态顺序: [theta, p, u, z]
  Eigen::Vector4d x_deviation;
  x_deviation << theta_now - target_theta_now / 180 * M_PI,         // θ - θ0 (目标侧倾角为0)
                            p_now - 0.0,                           // p - p0 (目标侧倾角速度为0)
                            u_now - u_ref,                         // u - u_ref (速度误差)
                            control_states_.single_input_f_speed_integral - 0.0;   // z - z0 (速度误差积分偏差)

  // 初始化上一时刻控制输入
  if (!control_states_.input_mpc_initialized)
  {
    control_states_.input_mpc_last_control_input = 0.0;
    control_states_.input_mpc_initialized = true;
  }

  // 构造MPC优化问题的二次规划矩阵
  // 目标函数: J = Σ(x'Qx + u'Ru + Δu'RdΔu)
  // 预测模型: x(k+1) = A_d*x(k) + B_d*u(k)

  // 计算矩阵维度
  const int state_dim = 4;
  const int control_dim = 1;
  const int pred_state_dim = state_dim * N_mpc;
  const int pred_control_dim = control_dim * M_mpc;

  // 构造预测矩阵 Φ 和 Θ
  // X = Φ*x(0) + Θ*U
  // 其中 X = [x(1); x(2); ...; x(N)]
  //      U = [u(0); u(1); ...; u(M-1); u(M-1); ...; u(M-1)]

  Eigen::MatrixXd Phi(pred_state_dim, state_dim);
  Eigen::MatrixXd Theta(pred_state_dim, pred_control_dim);
  Phi.setZero();
  Theta.setZero();

  // 构造Φ矩阵
  Eigen::Matrix4d A_power = A_d;
  for (int i = 0; i < N_mpc; ++i)
  {
    Phi.block<4, 4>(i * state_dim, 0) = A_power;
    A_power = A_power * A_d;
  }

  // 构造Θ矩阵
  for (int i = 0; i < N_mpc; ++i) {
    // 对于前M列，正常填充 A^(i-j)*B
    for (int j = 0; j <= std::min(i, M_mpc - 1); ++j) {
      Eigen::Matrix4d A_power = Eigen::Matrix4d::Identity();
      for (int k = 0; k < (i - j); ++k) {
        A_power = A_power * A_d;
        if (A_power.hasNaN() || A_power.array().abs().maxCoeff() > 1e6) {
          A_power.setZero();
          break;
        }
      }
      // 添加边界检查防止越界访问
      if (i * state_dim + 3 < Theta.rows() && j * control_dim < Theta.cols()) {
        Theta.block<4, 1>(i * state_dim, j * control_dim) = A_power * B_d;
      }
    }

    // 对于 i >= M 的行，累加后续控制输入的影响到最后一列
    if (i >= M_mpc) {
      Eigen::Matrix4d cumulative = Eigen::Matrix4d::Zero();
      for (int k = M_mpc; k <= i; ++k) {
        Eigen::Matrix4d A_power = Eigen::Matrix4d::Identity();
        for (int p = 0; p < (i - k); ++p) {
          A_power = A_power * A_d;
          if (A_power.hasNaN() || A_power.array().abs().maxCoeff() > 1e6) {
            A_power.setZero();
            break;
          }
        }
        cumulative += A_power;
      }
      // 添加边界检查防止越界访问
      if (i * state_dim + 3 < Theta.rows() && (M_mpc - 1) * control_dim < Theta.cols()) {
        Theta.block<4, 1>(i * state_dim, (M_mpc - 1) * control_dim) += cumulative * B_d;
      }
    }
  }

  // ===== 10. 构造权重矩阵 =====
  // 状态权重矩阵 Q_bar
  Eigen::MatrixXd Q_bar(pred_state_dim, pred_state_dim);
  Q_bar.setZero();
  for (int i = 0; i < N_mpc; ++i) {
    Q_bar.block<4, 4>(i * state_dim, i * state_dim) = Q_mpc;
  }

  // 控制输入权重矩阵 R_bar
  Eigen::MatrixXd R_bar(pred_control_dim, pred_control_dim);
  R_bar.setZero();
  for (int i = 0; i < M_mpc; ++i) {
    R_bar(i, i) = R_mpc(0, 0);
  }

  // 控制增量权重矩阵 Rd_bar
  Eigen::MatrixXd Rd_bar(pred_control_dim, pred_control_dim);
  Rd_bar.setZero();
  for (int i = 0; i < M_mpc; ++i) {
    Rd_bar(i, i) = Rd_mpc(0, 0);
  }

  // ===== 11. 构造控制增量矩阵 =====
  // ΔU = C_du * U - E_du * u(k-1)
  Eigen::MatrixXd C_du(pred_control_dim, pred_control_dim);
  C_du.setIdentity();
  for (int i = 1; i < M_mpc; ++i) {
    //C_du(i, i - 1) = -1.0;
    // 修复：对于单输入系统，每次只能设置1x1的块
    if (i * control_dim < C_du.rows() && (i - 1) * control_dim < C_du.cols()) {
      C_du.block<1, 1>(i * control_dim, (i - 1) * control_dim) = Eigen::Matrix<double, 1, 1>::Constant(-1.0);
    }
  }

  Eigen::MatrixXd E_du(pred_control_dim, control_dim);
  E_du.setZero();
  //E_du(0) = 1.0;
  // 修复：对于单输入系统，设置1x1的块
  if (E_du.rows() > 0 && E_du.cols() > 0) {
    E_du.block<1, 1>(0, 0) = Eigen::Matrix<double, 1, 1>::Constant(1.0);
  }

  // ===== 12. 构造二次规划问题的H和f矩阵 =====
  // H = Θ'*Q_bar*Θ + R_bar + C_du'*Rd_bar*C_du
  Eigen::MatrixXd H = Theta.transpose() * Q_bar * Theta + R_bar +
                      C_du.transpose() * Rd_bar * C_du;

  // f = Θ'*Q_bar*Φ*x(0) - C_du'*Rd_bar*E_du*u(k-1)
  Eigen::VectorXd f = Theta.transpose() * Q_bar * Phi * x_deviation -
                      C_du.transpose() * Rd_bar * E_du * control_states_.input_mpc_last_control_input;

  // 计算工作点的参考前轮驱动力 F_xf0
  double F_xf0 = cd * u_ref / std::cos(delta_cmd);  // 根据阻力模型计算参考驱动力

  // ===== 13. 求解二次规划 =====
  Eigen::VectorXd U_opt(pred_control_dim);

    // 使用带正则化的LU分解求解
    Eigen::MatrixXd H_reg = H + 1e-6 * Eigen::MatrixXd::Identity(pred_control_dim, pred_control_dim);
    U_opt = -H_reg.lu().solve(f);

  // ===== 14. 提取第一个控制输入 =====
  double F_xf_deviation = U_opt(0);

  // 更新上一时刻控制输入
  control_states_.input_mpc_last_control_input = F_xf_deviation;

  // ===== 15. 计算实际控制输出 =====
  double F_xf_cmd = F_xf0 + F_xf_deviation;

  // ===== 16. 添加离心力补偿 =====
  double centrifugal_compensation = 0.0;
  // 添加保护条件避免除零和数值不稳定
  if (std::abs(delta_cmd) > 0.01 && std::abs(u_now) > 0.1 && std::abs(std::sin(delta_cmd)) > 1e-6) {
    double centrifugal_force = M * u_now * u_now * h * std::cos(state.theta) * delta_cmd / vehicle_params_.WHEEL_BASE;
    centrifugal_compensation = -centrifugal_force / (h * std::sin(delta_cmd));

    // 限制补偿幅度
    double max_compensation = 0.3 * (config_.MAX_TORQUE / config_.WHEEL_RADIUS);
    centrifugal_compensation = BalanceController::clamp(centrifugal_compensation,
                                        -max_compensation, max_compensation);
  }

  // 应用离心力补偿
  F_xf_cmd += centrifugal_compensation;

  // ===== 17. 控制指令限幅 =====
  double F_max = config_.MAX_TORQUE / config_.WHEEL_RADIUS;
  F_xf_cmd = BalanceController::clamp(F_xf_cmd, -F_max, F_max);

  // ===== 18. 日志输出 =====
  RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 1000,
                       "单输入F-MPC: F_xf=%.2f(基准%.2f+偏差%.2f), δ=%.4f, θ=%.4f, u=%.2f/%.2f",
                       F_xf_cmd, F_xf0, F_xf_deviation, delta_cmd, theta_now, u_now, u_ref);

  return std::make_pair(F_xf_cmd, delta_cmd);
}

double BalanceController::phi_pi_controller(const RobotState& state, double dt)
{
  double phi_ref = get_heading_reference(state);
  double phi_now = state.phi;           // 当前航向角

  // 计算航向角误差
  double phi_error = normalize_angle(phi_ref - phi_now);
  if (std::abs(phi_error) < 0.0001) {
    phi_error = 0.0;
  }
  if (config_.PHI_PI_KI == 0.0) {
    control_states_.phi_pi_integral = 0.0;
  } else {
    // Preserve the original Kp-based bound; use Ki for integral-only control.
    const double gain = config_.PHI_PI_KP != 0.0 ? config_.PHI_PI_KP : config_.PHI_PI_KI;
    const double bound = config_.MAX_THETA_CORRECTION / std::abs(gain);
    control_states_.phi_pi_integral = BalanceController::clamp(
        control_states_.phi_pi_integral + phi_error * dt, -bound, bound);
  }

  // 总控制输出
  double correction = config_.PHI_PI_KP * phi_error + config_.PHI_PI_KI * control_states_.phi_pi_integral;

  // 限制总校正量，防止倾倒
  correction = BalanceController::clamp(correction, -config_.MAX_THETA_CORRECTION, config_.MAX_THETA_CORRECTION);

  RCLCPP_INFO_THROTTLE(
  this->get_logger(), *get_clock(), 1000,
  "phi_ref = %.2f deg, phi_now = %.2f deg, theta_ref = %.2f deg",
  phi_ref * 180 / M_PI,
  phi_now * 180 / M_PI,
  (config_.TARGET_THETA + correction) * 180 / M_PI);

  return correction;
}



// =============== 离散时间代数Riccati方程求解器 ===============
Eigen::Matrix2d BalanceController::solve_discrete_are(const Eigen::Matrix2d& A,
                                                      const Eigen::Matrix2d& B,
                                                      const Eigen::Matrix2d& Q,
                                                      const Eigen::Matrix2d& R)
{
  // 简化实现：使用迭代方法求解离散时间代数Riccati方程
  // A^T * P * A - P - A^T * P * B * (R + B^T * P * B)^(-1) * B^T * P * A + Q = 0

  Eigen::Matrix2d P = Q;  // 初始猜测
  Eigen::Matrix2d P_prev;
  const int max_iter = 100;
  const double tolerance = 1e-8;

  for (int i = 0; i < max_iter; ++i) {
    P_prev = P;

    Eigen::Matrix2d BPB = B.transpose() * P * B + R;
    Eigen::Matrix2d K = BPB.inverse() * B.transpose() * P * A;
    P = A.transpose() * P * (A - B * K) + Q;

    // 检查收敛性
    if ((P - P_prev).norm() < tolerance) {
      break;
    }
  }

  return P;
}

Eigen::Matrix3d BalanceController::solve_discrete_are(const Eigen::Matrix3d& A,
                                                      const Eigen::Matrix<double, 3, 2>& B,
                                                      const Eigen::Matrix3d& Q,
                                                      const Eigen::Matrix2d& R)
{
  // 简化实现：使用迭代方法求解离散时间代数Riccati方程 (3x3系统)
  // A^T * P * A - P - A^T * P * B * (R + B^T * P * B)^(-1) * B^T * P * A + Q = 0

  Eigen::Matrix3d P = Q;  // 初始猜测
  Eigen::Matrix3d P_prev;
  const int max_iter = 100;
  const double tolerance = 1e-8;

  for (int i = 0; i < max_iter; ++i) {
    P_prev = P;

    Eigen::Matrix2d BPB = B.transpose() * P * B + R;
    Eigen::Matrix<double, 2, 3> K = BPB.inverse() * B.transpose() * P * A;
    P = A.transpose() * P * (A - B * K) + Q;

    // 检查收敛性
    if ((P - P_prev).norm() < tolerance) {
      break;
    }
  }

  return P;
}

Eigen::Matrix4d BalanceController::solve_discrete_are(const Eigen::Matrix4d& A,
                                                      const Eigen::Matrix<double, 4, 2>& B,
                                                      const Eigen::Matrix4d& Q,
                                                      const Eigen::Matrix2d& R)
{
  // 简化实现：使用迭代方法求解离散时间代数Riccati方程 (4x4系统)
  // A^T * P * A - P - A^T * P * B * (R + B^T * P * B)^(-1) * B^T * P * A + Q = 0

  Eigen::Matrix4d P = Q;  // 初始猜测
  Eigen::Matrix4d P_prev;
  const int max_iter = 100;
  const double tolerance = 1e-8;

  for (int i = 0; i < max_iter; ++i) {
    P_prev = P;

    Eigen::Matrix2d BPB = B.transpose() * P * B + R;
    Eigen::Matrix<double, 2, 4> K = BPB.inverse() * B.transpose() * P * A;
    P = A.transpose() * P * (A - B * K) + Q;

    // 检查收敛性
    if ((P - P_prev).norm() < tolerance) {
      break;
    }
  }

  return P;
}

// 为单输入系统添加新的重载版本
Eigen::Matrix4d BalanceController::solve_discrete_are(const Eigen::Matrix4d& A,
                                                      const Eigen::Matrix<double, 4, 1>& B,
                                                      const Eigen::Matrix4d& Q,
                                                      const Eigen::Matrix<double, 1, 1>& R)
{
  // 简化实现：使用迭代方法求解离散时间代数Riccati方程 (4x1系统)
  // A^T * P * A - P - A^T * P * B * (R + B^T * P * B)^(-1) * B^T * P * A + Q = 0

  Eigen::Matrix4d P = Q;  // 初始猜测
  Eigen::Matrix4d P_prev;
  const int max_iter = 100;
  const double tolerance = 1e-8;

  for (int i = 0; i < max_iter; ++i) {
    P_prev = P;

    Eigen::Matrix<double, 1, 1> BPB = B.transpose() * P * B + R;
    Eigen::Matrix<double, 1, 4> K = BPB.inverse() * B.transpose() * P * A;
    P = A.transpose() * P * (A - B * K) + Q;

    // 检查收敛性
    if ((P - P_prev).norm() < tolerance) {
      break;
    }
  }

  return P;
}


/* double BalanceController::estimate_lateral_velocity_from_ins(double dt)
{
  // 使用IMU的横向加速度积分估计横向速度
  double ay = base_link_state_.linear_acceleration[1];

  // 去除重力分量
  double ay_corrected = ay - 9.81 * std::sin(roll_);

  // 简单积分
  state_estimator_.v_integral += ay_corrected * dt;

  // 加入衰减因子防止漂移
  state_estimator_.v_integral *= 0.98;

  return state_estimator_.v_integral;
} */



}  // namespace balance_assist_controller
