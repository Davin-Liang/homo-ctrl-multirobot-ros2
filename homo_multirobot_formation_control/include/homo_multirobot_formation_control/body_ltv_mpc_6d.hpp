#pragma once

/// @file body 系航向耦合 Delay-Aware LTV-MPC 核心（无 ROS 依赖）。
///
/// 对应 ltv_mpc_sim 的 BodyLtvMpc：状态 x=[px,py,theta,vx_body,vy_body,omega]，
/// 命令 u=[vx_cmd_body,vy_cmd_body,omega_cmd]。非线性离散模型显式包含
/// d(p_dot)/d(theta)=R(theta)J v_body 的航向耦合项，输入时延通过 7 步命令
/// 队列增广为 27 维，逐 horizon 步做复步离散 Jacobian 并凝聚成 QP 用 OSQP 求解。
///
/// 工程约定（与 6d_map_hpc_artstein / 6d_delay_mpc 一致）：
///   1. 本类只维护“已发布 body 命令”队列 history_，物理对象（真实机器人或
///      sim_motor_delay 节点）拥有独立队列，两者不复用状态；
///   2. 参考域（states/body_commands）由调用方从实测 Leader 外推生成，本类不
///      感知 Leader 来源。

#include <Eigen/Dense>

#include <cmath>
#include <deque>
#include <memory>

namespace formation_control {

/// 平面坐标变换与角度工具（供 ROS 节点与测试复用）。
inline double wrap_to_pi(double a) { return std::atan2(std::sin(a), std::cos(a)); }

inline double align_angle(double reference, double anchor) {
  return anchor + wrap_to_pi(reference - anchor);
}

inline Eigen::Vector2d body_to_map(double yaw, const Eigen::Vector2d& v_body) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return Eigen::Vector2d(c * v_body(0) - s * v_body(1), s * v_body(0) + c * v_body(1));
}

inline Eigen::Vector2d map_to_body(double yaw, const Eigen::Vector2d& v_map) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return Eigen::Vector2d(c * v_map(0) + s * v_map(1), -s * v_map(0) + c * v_map(1));
}

/// 单步非线性离散推进（5 点 Gauss–Legendre 位置求积 + 解析速度/航向更新）。
Eigen::Matrix<double, 6, 1> discrete_step(const Eigen::Matrix<double, 6, 1>& state,
                                          const Eigen::Vector3d& command, double dt,
                                          const Eigen::Vector3d& tau);

/// 复步微分计算离散 Jacobian（Ad 6x6、Bd 6x3）。
void discrete_jacobians(const Eigen::Matrix<double, 6, 1>& state,
                        const Eigen::Vector3d& command, double dt,
                        const Eigen::Vector3d& tau, Eigen::MatrixXd& ad, Eigen::MatrixXd& bd);

/// 6 维状态 + 输入时延队列增广为 6+3*d 维的 (Az, Bz)。
void augment_delay_model(const Eigen::MatrixXd& ad, const Eigen::MatrixXd& bd, int delay_steps,
                         Eigen::MatrixXd& az, Eigen::MatrixXd& bz);

/// LTV 序列凝聚：返回 x[1..N] 关于 z0 与 u[0..N-1] 的 (Phi, Gamma)。
void condense_ltv(const std::vector<Eigen::MatrixXd>& a_sequence,
                  const std::vector<Eigen::MatrixXd>& b_sequence, int state_rows,
                  Eigen::MatrixXd& phi, Eigen::MatrixXd& gamma);

/// 相邻样本一阶差分矩阵 D（3N x 3N）。
Eigen::MatrixXd first_difference(int horizon);

/// 单次求解所需的参考域：body 系状态参考 (N+1)x6 与 body 系前馈命令 Nx3，
/// 与 ltv_mpc_sim 的 ReferenceHorizon 对齐。
struct BodyLtvReference {
  Eigen::MatrixXd states;         // (horizon+1) x 6
  Eigen::MatrixXd body_commands;  // horizon x 3
};

struct BodyLtvMpcConfig {
  double dt = 0.05;
  Eigen::Vector3d tau = Eigen::Vector3d::Constant(0.43);
  int delay_steps = 7;
  int horizon = 20;

  // 状态代价 [px,py,yaw,vx_body,vy_body,omega]；默认取 ltv_mpc_sim 归一化结论
  //（位置权重压低、yaw 权重抬高），与 config/default.yaml 一致。
  Eigen::Matrix<double, 6, 1> q;
  Eigen::Matrix<double, 6, 1> q_terminal;
  Eigen::Vector3d r = Eigen::Vector3d::Constant(0.1);
  Eigen::Vector3d r_delta = Eigen::Vector3d::Constant(0.2);

  // body 命令幅值硬约束 [vx,vy,omega]。
  Eigen::Vector3d command_abs = Eigen::Vector3d(1.0, 1.0, 0.8);
  // 是否启用相邻样本命令变化率硬约束；对应 ltv_mpc_sim 的 enforce_command_rate。
  bool enforce_command_slew = false;
  // 相邻样本允许的 body 命令增量（每采样一步，非每秒速率）。
  Eigen::Vector3d slew_max = Eigen::Vector3d(2.0, 2.0, 1.6);

  double osqp_eps_abs = 1e-5;
  double osqp_eps_rel = 1e-5;
  int osqp_max_iter = 4000;

  BodyLtvMpcConfig();
};

struct BodyLtvMpcResult {
  Eigen::Vector3d command = Eigen::Vector3d::Zero();
  bool acceptable = false;
  bool fallback = false;
  int status = 0;
  double solve_ms = 0.0;
  int iterations = 0;
  double max_primal_violation = 0.0;
  Eigen::MatrixXd predicted_states;  // horizon x 6

  bool is_acceptable() const { return acceptable; }
};

class BodyLtvMpc {
 public:
  explicit BodyLtvMpc(const BodyLtvMpcConfig& config);
  ~BodyLtvMpc();

  /// 用一条合法 body 命令填满延迟队列并清空上一周期最优序列。
  void reset(const Eigen::Vector3d& previous_body);

  /// 记录一条实际发布的 body 命令（左移队列、追加队尾）。
  void push_applied_command(const Eigen::Vector3d& body_command);

  int delay_steps() const { return config_.delay_steps; }

  /// 求解一次 LTV-MPC。state 为 6 维 body 系状态，reference 为参考域。
  /// 返回首个 body 命令；OSQP 不可接受时回退到上一条合法命令并标记 fallback。
  BodyLtvMpcResult solve(const Eigen::Matrix<double, 6, 1>& state,
                         const BodyLtvReference& reference);

 private:
  struct SolverCache;
  BodyLtvMpcConfig config_;
  std::deque<Eigen::Vector3d> history_;
  std::unique_ptr<SolverCache> cache_;
  Eigen::VectorXd previous_sequence_;  // 3*N，未初始化时为空
  Eigen::VectorXd last_delta_;         // 3*N warm start
  Eigen::Vector3d previous_body_ = Eigen::Vector3d::Zero();
};

}  // namespace formation_control
