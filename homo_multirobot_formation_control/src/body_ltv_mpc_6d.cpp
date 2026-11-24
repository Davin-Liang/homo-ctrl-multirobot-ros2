#include "homo_multirobot_formation_control/body_ltv_mpc_6d.hpp"

#include <osqp/osqp.h>

#include <chrono>
#include <cmath>
#include <complex>
#include <limits>
#include <stdexcept>
#include <vector>

namespace formation_control {
namespace {

using Cscalar = std::complex<double>;

// 5 点 Gauss–Legendre 求积节点/权重，对应 ltv_mpc_sim 的 quadrature_order=5。
constexpr double kGaussNodes[5] = {
    -0.9061798459386640, -0.5384693101056831, 0.0,
     0.5384693101056831,  0.9061798459386640};
constexpr double kGaussWeights[5] = {
    0.2369268850561891, 0.4786286704993665, 0.5688888888888889,
    0.4786286704993665, 0.2369268850561891};

template <typename S>
Eigen::Matrix<S, 2, 1> body_to_map_scalar(S theta, const Eigen::Matrix<S, 2, 1>& v) {
  const S c = std::cos(theta);
  const S s = std::sin(theta);
  Eigen::Matrix<S, 2, 1> out;
  out(0) = c * v(0) - s * v(1);
  out(1) = s * v(0) + c * v(1);
  return out;
}

template <typename S>
Eigen::Matrix<S, 6, 1> discrete_step_scalar(const Eigen::Matrix<S, 6, 1>& state,
                                            const Eigen::Matrix<S, 3, 1>& command,
                                            double dt, const Eigen::Vector3d& tau) {
  Eigen::Matrix<S, 2, 1> position_integral = Eigen::Matrix<S, 2, 1>::Zero();
  for (int q = 0; q < 5; ++q) {
    const double sample = 0.5 * dt * (kGaussNodes[q] + 1.0);
    const double weight = kGaussWeights[q];
    Eigen::Matrix<S, 3, 1> decay;
    for (int k = 0; k < 3; ++k) decay(k) = std::exp(-sample / tau(k));
    Eigen::Matrix<S, 3, 1> velocity;
    for (int k = 0; k < 3; ++k)
      velocity(k) = command(k) + decay(k) * (state(3 + k) - command(k));
    const S heading = state(2) + command(2) * sample +
                      tau(2) * (state(5) - command(2)) * (S(1.0) - decay(2));
    const Eigen::Matrix<S, 2, 1> v2 = velocity.template head<2>();
    position_integral += weight * body_to_map_scalar(heading, v2);
  }
  Eigen::Matrix<S, 3, 1> final_decay;
  for (int k = 0; k < 3; ++k) final_decay(k) = std::exp(-dt / tau(k));
  Eigen::Matrix<S, 6, 1> result;
  result.template head<2>() = state.template head<2>() + 0.5 * dt * position_integral;
  result(2) = state(2) + command(2) * dt +
              tau(2) * (state(5) - command(2)) * (S(1.0) - final_decay(2));
  for (int k = 0; k < 3; ++k)
    result(3 + k) = command(k) + final_decay(k) * (state(3 + k) - command(k));
  return result;
}

// 展平 (rows x cols) 矩阵为按行排列的列向量。
Eigen::VectorXd flatten_rows(const Eigen::MatrixXd& m) {
  Eigen::VectorXd v(m.rows() * m.cols());
  for (int r = 0; r < m.rows(); ++r) v.segment(r * m.cols(), m.cols()) = m.row(r).transpose();
  return v;
}

// OSQP 稠密 CSC（P 用上三角、A 用全量），LTV Hessian 恒为稠密故不裁剪零元素。
struct CscDense {
  std::vector<c_float> x;
  std::vector<c_int> i, p;
  csc* value = nullptr;
  int rows = 0;
  int cols = 0;

  CscDense(const Eigen::MatrixXd& m, bool upper) {
    rows = static_cast<int>(m.rows());
    cols = static_cast<int>(m.cols());
    p.reserve(cols + 1);
    p.push_back(0);
    for (int col = 0; col < cols; ++col) {
      for (int row = 0; row < rows; ++row) {
        if (!upper || row <= col) {
          i.push_back(row);
          x.push_back(static_cast<c_float>(m(row, col)));
        }
      }
      p.push_back(static_cast<c_int>(x.size()));
    }
    value = csc_matrix(rows, cols, static_cast<c_int>(x.size()), x.data(), i.data(), p.data());
  }
  ~CscDense() {
    if (value) c_free(value);
  }
};

std::vector<c_float> upper_values(const Eigen::MatrixXd& m) {
  std::vector<c_float> out;
  out.reserve(m.cols() * (m.cols() + 1) / 2);
  for (int col = 0; col < m.cols(); ++col)
    for (int row = 0; row <= col; ++row)
      out.push_back(static_cast<c_float>(m(row, col)));
  return out;
}

}  // namespace

Eigen::Matrix<double, 6, 1> discrete_step(const Eigen::Matrix<double, 6, 1>& state,
                                          const Eigen::Vector3d& command, double dt,
                                          const Eigen::Vector3d& tau) {
  return discrete_step_scalar(state, command, dt, tau);
}

void discrete_jacobians(const Eigen::Matrix<double, 6, 1>& state,
                        const Eigen::Vector3d& command, double dt,
                        const Eigen::Vector3d& tau, Eigen::MatrixXd& ad, Eigen::MatrixXd& bd) {
  const double step = 1e-20;
  using C6 = Eigen::Matrix<Cscalar, 6, 1>;
  using C3 = Eigen::Matrix<Cscalar, 3, 1>;
  ad.resize(6, 6);
  bd.resize(6, 3);
  const C6 x = state.cast<Cscalar>();
  const C3 u = command.cast<Cscalar>();
  for (int col = 0; col < 6; ++col) {
    C6 perturbed = x;
    perturbed(col) += Cscalar(0.0, step);
    const C6 out = discrete_step_scalar(perturbed, u, dt, tau);
    for (int row = 0; row < 6; ++row) ad(row, col) = out(row).imag() / step;
  }
  for (int col = 0; col < 3; ++col) {
    C3 perturbed = u;
    perturbed(col) += Cscalar(0.0, step);
    const C6 out = discrete_step_scalar(x, perturbed, dt, tau);
    for (int row = 0; row < 6; ++row) bd(row, col) = out(row).imag() / step;
  }
}

void augment_delay_model(const Eigen::MatrixXd& ad, const Eigen::MatrixXd& bd,
                         int delay_steps, Eigen::MatrixXd& az, Eigen::MatrixXd& bz) {
  const int size = 6 + 3 * delay_steps;
  az = Eigen::MatrixXd::Zero(size, size);
  bz = Eigen::MatrixXd::Zero(size, 3);
  az.topLeftCorner(6, 6) = ad;
  if (delay_steps == 0) {
    bz.topRows(6) = bd;
    return;
  }
  az.block(0, 6, 6, 3) = bd;
  for (int k = 0; k < delay_steps - 1; ++k)
    az.block(6 + 3 * k, 9 + 3 * k, 3, 3) = Eigen::Matrix3d::Identity();
  bz.bottomRows(3) = Eigen::Matrix3d::Identity();
}

void condense_ltv(const std::vector<Eigen::MatrixXd>& a_sequence,
                  const std::vector<Eigen::MatrixXd>& b_sequence, int state_rows,
                  Eigen::MatrixXd& phi, Eigen::MatrixXd& gamma) {
  const int horizon = static_cast<int>(a_sequence.size());
  const int state_size = static_cast<int>(a_sequence[0].rows());
  const int input_size = static_cast<int>(b_sequence[0].cols());
  phi = Eigen::MatrixXd::Zero(state_rows * horizon, state_size);
  gamma = Eigen::MatrixXd::Zero(state_rows * horizon, input_size * horizon);
  Eigen::MatrixXd transition = Eigen::MatrixXd::Identity(state_size, state_size);
  std::vector<Eigen::MatrixXd> effects;
  effects.reserve(horizon);
  for (int step = 0; step < horizon; ++step) {
    transition = a_sequence[step] * transition;
    for (auto& effect : effects) effect = a_sequence[step] * effect;
    effects.push_back(b_sequence[step]);
    phi.block(state_rows * step, 0, state_rows, state_size) = transition.topRows(state_rows);
    for (int ctrl = 0; ctrl < static_cast<int>(effects.size()); ++ctrl) {
      gamma.block(state_rows * step, input_size * ctrl, state_rows, input_size) =
          effects[ctrl].topRows(state_rows);
    }
  }
}

Eigen::MatrixXd first_difference(int horizon) {
  const int n = 3 * horizon;
  Eigen::MatrixXd d = Eigen::MatrixXd::Zero(n, n);
  for (int k = 0; k < horizon; ++k) {
    d.block<3, 3>(3 * k, 3 * k) = Eigen::Matrix3d::Identity();
    if (k) d.block<3, 3>(3 * k, 3 * (k - 1)) = -Eigen::Matrix3d::Identity();
  }
  return d;
}

struct BodyLtvMpc::SolverCache {
  Eigen::MatrixXd qbar, rbar, rdbar, dmat, amat;
  std::unique_ptr<CscDense> p_mat, a_mat;
  OSQPData data{};
  OSQPSettings settings{};
  OSQPWorkspace* work = nullptr;
  std::vector<c_float> warm;
  int nu = 0;
  int m = 0;
  bool built = false;
  ~SolverCache() {
    if (work) osqp_cleanup(work);
  }
};

BodyLtvMpcConfig::BodyLtvMpcConfig() {
  q << 4.0, 4.0, 80.0, 2.0, 2.0, 10.0;
  q_terminal << 20.0, 20.0, 400.0, 8.0, 8.0, 40.0;
}

BodyLtvMpc::BodyLtvMpc(const BodyLtvMpcConfig& config) : config_(config) {
  if (config_.dt <= 0.0 || config_.delay_steps < 0 || config_.horizon <= 0 ||
      (config_.tau.array() <= 0.0).any() || (config_.command_abs.array() <= 0.0).any()) {
    throw std::invalid_argument("invalid body LTV-MPC config");
  }
  if ((config_.q.array() < 0.0).any() || (config_.q_terminal.array() < 0.0).any() ||
      (config_.r.array() <= 0.0).any() || (config_.r_delta.array() <= 0.0).any()) {
    throw std::invalid_argument("invalid body LTV-MPC weights");
  }
  reset(Eigen::Vector3d::Zero());
}

BodyLtvMpc::~BodyLtvMpc() = default;

void BodyLtvMpc::reset(const Eigen::Vector3d& previous_body) {
  history_.assign(config_.delay_steps, previous_body);
  previous_body_ = previous_body;
  previous_sequence_.resize(0);
  last_delta_.resize(0);
}

void BodyLtvMpc::push_applied_command(const Eigen::Vector3d& body_command) {
  if (config_.delay_steps > 0) {
    history_.pop_front();
    history_.push_back(body_command);
  }
  previous_body_ = body_command;
}

BodyLtvMpcResult BodyLtvMpc::solve(const Eigen::Matrix<double, 6, 1>& state,
                                   const BodyLtvReference& reference) {
  const int N = config_.horizon;
  const int d = config_.delay_steps;
  const int nu = 3 * N;

  if (reference.states.rows() != N + 1 || reference.states.cols() != 6 ||
      reference.body_commands.rows() != N || reference.body_commands.cols() != 3) {
    throw std::invalid_argument("reference horizon must be (N+1)x6 states and Nx3 commands");
  }

  BodyLtvMpcResult out;
  const auto start = std::chrono::steady_clock::now();

  if (!cache_) cache_ = std::make_unique<SolverCache>();
  auto& cache = *cache_;

  // 实际 body 命令队列（最旧 -> 最新）。
  Eigen::MatrixXd history(d, 3);
  for (int k = 0; k < d; ++k) history.row(k) = history_[k].transpose();

  // 名义命令序列：左移上一周期最优序列并追加前馈末端。
  Eigen::MatrixXd commands(N, 3);
  if (previous_sequence_.size() == 0) {
    commands = reference.body_commands;
  } else {
    for (int k = 0; k < N - 1; ++k)
      commands.row(k) = previous_sequence_.segment<3>(3 * (k + 1)).transpose();
    commands.row(N - 1) = reference.body_commands.row(N - 1);
  }

  // 非线性名义滚动（从实测增广状态出发）。
  Eigen::MatrixXd states(N + 1, 6);
  Eigen::MatrixXd applied(N, 3);
  Eigen::MatrixXd hist = history;
  states.row(0) = state.transpose();
  for (int k = 0; k < N; ++k) {
    const Eigen::Vector3d applied_k =
        (d > 0) ? hist.row(0).transpose() : commands.row(k).transpose();
    applied.row(k) = applied_k.transpose();
    states.row(k + 1) =
        discrete_step(states.row(k).transpose(), applied_k, config_.dt, config_.tau).transpose();
    if (d > 0) {
      for (int r = 0; r < d - 1; ++r) hist.row(r) = hist.row(r + 1);
      hist.row(d - 1) = commands.row(k);
    }
  }

  // 逐步线性化 + 时延增广 + 凝聚。
  std::vector<Eigen::MatrixXd> a_sequence(N), b_sequence(N);
  for (int k = 0; k < N; ++k) {
    Eigen::MatrixXd ad, bd, az, bz;
    discrete_jacobians(states.row(k).transpose(), applied.row(k).transpose(), config_.dt,
                       config_.tau, ad, bd);
    augment_delay_model(ad, bd, d, az, bz);
    a_sequence[k] = std::move(az);
    b_sequence[k] = std::move(bz);
  }
  Eigen::MatrixXd phi, gamma;
  condense_ltv(a_sequence, b_sequence, 6, phi, gamma);

  // 参考 yaw 对齐到名义连续航向附近。
  Eigen::MatrixXd reference_states = reference.states.block(1, 0, N, 6);
  for (int k = 0; k < N; ++k)
    reference_states(k, 2) = align_angle(reference_states(k, 2), states(k + 1, 2));

  if (!cache.built) {
    cache.qbar = Eigen::MatrixXd::Zero(6 * N, 6 * N);
    cache.rbar = Eigen::MatrixXd::Zero(nu, nu);
    cache.rdbar = Eigen::MatrixXd::Zero(nu, nu);
    cache.dmat = first_difference(N);
    for (int k = 0; k < N; ++k) {
      const Eigen::Matrix<double, 6, 1>& w = (k + 1 == N) ? config_.q_terminal : config_.q;
      cache.qbar.block<6, 6>(6 * k, 6 * k) = w.asDiagonal();
      cache.rbar.block<3, 3>(3 * k, 3 * k) = config_.r.asDiagonal();
      cache.rdbar.block<3, 3>(3 * k, 3 * k) = config_.r_delta.asDiagonal();
    }
    cache.nu = nu;
    cache.m = nu + (config_.enforce_command_slew ? nu : 0);
    cache.amat = Eigen::MatrixXd::Zero(cache.m, nu);
    cache.amat.topRows(nu) = Eigen::MatrixXd::Identity(nu, nu);
    if (config_.enforce_command_slew) cache.amat.bottomRows(nu) = cache.dmat;
    cache.built = true;
  }

  const Eigen::VectorXd nominal_native = flatten_rows(commands);
  const Eigen::VectorXd nominal_body = nominal_native;  // body LTV 下 native->body 为单位变换
  const Eigen::VectorXd state_error =
      flatten_rows(states.block(1, 0, N, 6)) - flatten_rows(reference_states);
  const Eigen::VectorXd input_error = nominal_body - flatten_rows(reference.body_commands);
  Eigen::VectorXd previous_vector = Eigen::VectorXd::Zero(nu);
  previous_vector.head<3>() = previous_body_;
  const Eigen::VectorXd slew_offset = cache.dmat * nominal_body - previous_vector;

  Eigen::MatrixXd hessian =
      2.0 * (gamma.transpose() * cache.qbar * gamma + cache.rbar +
             cache.dmat.transpose() * cache.rdbar * cache.dmat);
  hessian = 0.5 * (hessian + hessian.transpose());
  Eigen::VectorXd linear =
      2.0 * (gamma.transpose() * cache.qbar * state_error + cache.rbar * input_error +
             cache.dmat.transpose() * cache.rdbar * slew_offset);

  Eigen::VectorXd command_limit(nu);
  for (int k = 0; k < N; ++k) command_limit.segment<3>(3 * k) = config_.command_abs;
  const int m = cache.m;
  Eigen::VectorXd lower(m), upper(m);
  lower.head(nu) = -command_limit - nominal_body;
  upper.head(nu) = command_limit - nominal_body;
  if (config_.enforce_command_slew) {
    Eigen::VectorXd slew_limit(nu);
    for (int k = 0; k < N; ++k) slew_limit.segment<3>(3 * k) = config_.slew_max;
    lower.tail(nu) = -slew_limit - slew_offset;
    upper.tail(nu) = slew_limit - slew_offset;
  }

  std::vector<c_float> q(nu), l(m), u(m);
  for (int i = 0; i < nu; ++i) q[i] = static_cast<c_float>(linear(i));
  for (int i = 0; i < m; ++i) {
    l[i] = static_cast<c_float>(lower(i));
    u[i] = static_cast<c_float>(upper(i));
  }

  if (!cache.work) {
    cache.p_mat = std::make_unique<CscDense>(hessian, true);
    cache.a_mat = std::make_unique<CscDense>(cache.amat, false);
    cache.data.n = nu;
    cache.data.m = m;
    cache.data.P = cache.p_mat->value;
    cache.data.A = cache.a_mat->value;
    cache.data.q = q.data();
    cache.data.l = l.data();
    cache.data.u = u.data();
    osqp_set_default_settings(&cache.settings);
    cache.settings.verbose = false;
    cache.settings.eps_abs = config_.osqp_eps_abs;
    cache.settings.eps_rel = config_.osqp_eps_rel;
    cache.settings.max_iter = config_.osqp_max_iter;
    cache.settings.warm_start = true;
    cache.settings.polish = false;
    if (osqp_setup(&cache.work, &cache.data, &cache.settings) != 0) cache.work = nullptr;
    cache.warm.assign(nu, 0.0);
  }

  if (cache.work) {
    const std::vector<c_float> px = upper_values(hessian);
    osqp_update_P(cache.work, px.data(), OSQP_NULL, 0);
    osqp_update_lin_cost(cache.work, q.data());
    osqp_update_bounds(cache.work, l.data(), u.data());
    if (last_delta_.size() == static_cast<Eigen::Index>(nu)) {
      for (int i = 0; i < nu; ++i) cache.warm[i] = static_cast<c_float>(last_delta_(i));
    } else {
      std::fill(cache.warm.begin(), cache.warm.end(), 0.0f);
    }
    osqp_warm_start_x(cache.work, cache.warm.data());
    osqp_solve(cache.work);

    out.status = cache.work->info->status_val;
    out.iterations = static_cast<int>(cache.work->info->iter);

    Eigen::VectorXd delta(nu);
    for (int i = 0; i < nu; ++i) delta(i) = cache.work->solution->x[i];

    Eigen::VectorXd ax = cache.amat * delta;
    double violation = 0.0;
    for (int i = 0; i < m; ++i) {
      violation = std::max(violation, lower(i) - ax(i));
      violation = std::max(violation, ax(i) - upper(i));
    }
    violation = std::max(0.0, violation);
    out.max_primal_violation = violation;

    const bool solved = (out.status == OSQP_SOLVED || out.status == OSQP_SOLVED_INACCURATE);
    const bool finite = delta.allFinite();
    out.acceptable = solved && finite && violation <= 10.0 * config_.osqp_eps_abs;

    if (out.acceptable) {
      const Eigen::VectorXd sequence = nominal_native + delta;
      previous_sequence_ = sequence;
      last_delta_ = delta;
      for (int i = 0; i < nu; ++i) cache.warm[i] = static_cast<c_float>(delta(i));
      out.command = sequence.head<3>();
      const Eigen::VectorXd pred = flatten_rows(states.block(1, 0, N, 6)) + gamma * delta;
      out.predicted_states.resize(N, 6);
      for (int k = 0; k < N; ++k) out.predicted_states.row(k) = pred.segment<6>(6 * k).transpose();
      out.fallback = false;
    } else {
      out.command = previous_body_;
      out.fallback = true;
      out.predicted_states =
          Eigen::MatrixXd::Constant(N, 6, std::numeric_limits<double>::quiet_NaN());
    }
  } else {
    out.command = previous_body_;
    out.fallback = true;
    out.acceptable = false;
    out.predicted_states =
        Eigen::MatrixXd::Constant(N, 6, std::numeric_limits<double>::quiet_NaN());
  }

  out.solve_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  return out;
}

}  // namespace formation_control
