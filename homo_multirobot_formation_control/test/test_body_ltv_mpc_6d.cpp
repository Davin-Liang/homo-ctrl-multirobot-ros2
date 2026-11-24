// 对齐 ltv_mpc_sim/tests 的 body 系航向耦合 LTV-MPC 核心数值测试（无 ROS 依赖）。
//
// 覆盖：坐标变换互逆、解析一阶速度/航向、RK4 高精度位置参考、复步离散 Jacobian
// 对中心有限差分、7 步时延增广结构与首次作用索引、凝聚预测对逐步递推、差分矩阵
// 结构、零平衡 Hessian 半正定、零平衡求解不回退、命令幅值硬约束。

#include "homo_multirobot_formation_control/body_ltv_mpc_6d.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace formation_control;

using Vec6 = Eigen::Matrix<double, 6, 1>;
using Vec3 = Eigen::Vector3d;

static int g_failures = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);              \
      ++g_failures;                                                            \
    }                                                                          \
  } while (0)

static void check_near(const char* what, double a, double b, double tol) {
  if (std::abs(a - b) > tol) {
    std::printf("FAIL %s: |%.17g - %.17g| = %.3g > %.3g\n", what, a, b, std::abs(a - b), tol);
    ++g_failures;
  }
}

static void check_mat_near(const char* what, const Eigen::MatrixXd& a, const Eigen::MatrixXd& b,
                           double tol) {
  if (a.rows() != b.rows() || a.cols() != b.cols()) {
    std::printf("FAIL %s: shape mismatch (%ld,%ld) vs (%ld,%ld)\n", what,
                static_cast<long>(a.rows()), static_cast<long>(a.cols()),
                static_cast<long>(b.rows()), static_cast<long>(b.cols()));
    ++g_failures;
    return;
  }
  const double max_diff = (a - b).cwiseAbs().maxCoeff();
  if (max_diff > tol) {
    std::printf("FAIL %s: max abs diff %.3g > %.3g\n", what, max_diff, tol);
    ++g_failures;
  }
}

// 连续 RHS 高精度 RK4 参考积分（用于独立验证离散位置更新）。
static Vec6 rk4_reference(const Vec6& state, const Vec3& command, double dt, const Vec3& tau,
                          int sub_steps) {
  auto rhs = [&](const Vec6& x) {
    Vec6 out;
    out.head<2>() = body_to_map(x(2), x.segment<2>(3));
    out(2) = x(5);
    out.tail<3>() = (command - x.tail<3>()).array() / tau.array();
    return out;
  };
  Vec6 x = state;
  const double h = dt / sub_steps;
  for (int i = 0; i < sub_steps; ++i) {
    const Vec6 k1 = rhs(x);
    const Vec6 k2 = rhs(x + 0.5 * h * k1);
    const Vec6 k3 = rhs(x + 0.5 * h * k2);
    const Vec6 k4 = rhs(x + h * k3);
    x += (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
  }
  return x;
}

static Eigen::MatrixXd central_jacobian_state(const Vec6& x, const Vec3& u, double dt,
                                              const Vec3& tau, double h = 1e-6) {
  Eigen::MatrixXd j(6, 6);
  for (int c = 0; c < 6; ++c) {
    Vec6 xp = x, xm = x;
    xp(c) += h;
    xm(c) -= h;
    j.col(c) = (discrete_step(xp, u, dt, tau) - discrete_step(xm, u, dt, tau)) / (2.0 * h);
  }
  return j;
}

static Eigen::MatrixXd central_jacobian_command(const Vec6& x, const Vec3& u, double dt,
                                                const Vec3& tau, double h = 1e-6) {
  Eigen::MatrixXd j(6, 3);
  for (int c = 0; c < 3; ++c) {
    Vec3 up = u, um = u;
    up(c) += h;
    um(c) -= h;
    j.col(c) = (discrete_step(x, up, dt, tau) - discrete_step(x, um, dt, tau)) / (2.0 * h);
  }
  return j;
}

static BodyLtvReference zero_reference(int horizon) {
  BodyLtvReference ref;
  ref.states = Eigen::MatrixXd::Zero(horizon + 1, 6);
  ref.body_commands = Eigen::MatrixXd::Zero(horizon, 3);
  return ref;
}

static void test_rotation_inverse() {
  const double yaw = 1.1;
  const Eigen::Vector2d v(0.3, -0.2);
  const Eigen::Vector2d roundtrip = map_to_body(yaw, body_to_map(yaw, v));
  CHECK((roundtrip - v).norm() < 1e-14);
}

static void test_discrete_velocity_heading_analytic() {
  const Vec6 state = (Vec6() << 0.0, 0.0, 0.2, 0.3, -0.1, 0.4).finished();
  const Vec3 command(-0.2, 0.2, -0.1);
  const double dt = 0.05;
  const Vec3 tau = Vec3::Constant(0.43);
  const Vec6 result = discrete_step(state, command, dt, tau);

  const Vec3 decay = (-dt / tau.array()).exp();
  for (int k = 0; k < 3; ++k)
    check_near("velocity analytic", result(3 + k), command(k) + decay(k) * (state(3 + k) - command(k)),
               1e-14);
  const double expected_theta =
      state(2) + command(2) * dt + tau(2) * (state(5) - command(2)) * (1.0 - decay(2));
  check_near("heading analytic", result(2), expected_theta, 1e-14);
}

static void test_discrete_position_matches_rk4() {
  const Vec3 tau(0.43, 0.51, 0.37);
  const double dt = 0.05;
  const Vec6 cases_state[] = {
      (Vec6() << 0.2, -0.3, 0.0, 0.35, 0.0, 0.0).finished(),
      (Vec6() << 0.2, -0.3, 1.1, 0.0, 0.0, 0.7).finished(),
      (Vec6() << 0.2, -0.3, 1.1, 0.35, 0.0, 0.7).finished(),
      (Vec6() << 0.2, -0.3, 1.1, 0.35, -0.22, 0.7).finished(),
  };
  const Vec3 cases_command[] = {
      Vec3(0.1, 0.0, 0.0),
      Vec3(0.0, 0.0, -0.4),
      Vec3(-0.1, 0.0, -0.4),
      Vec3(-0.1, 0.25, -0.4),
  };
  for (int i = 0; i < 4; ++i) {
    const Vec6 actual = discrete_step(cases_state[i], cases_command[i], dt, tau);
    const Vec6 expected = rk4_reference(cases_state[i], cases_command[i], dt, tau, 20000);
    for (int k = 0; k < 6; ++k) check_near("position vs rk4", actual(k), expected(k), 2e-11);
  }
}

static void test_discrete_heading_unwrapped() {
  const Vec6 state = (Vec6() << 0.0, 0.0, M_PI - 0.01, 0.0, 0.0, 1.0).finished();
  const Vec6 result = discrete_step(state, Vec3(0.0, 0.0, 1.0), 0.05, Vec3::Ones());
  CHECK(result(2) > M_PI);
}

static void test_complex_step_jacobians_match_central_difference() {
  const Vec6 state = (Vec6() << 0.2, -0.3, 1.1, 0.35, -0.22, 0.7).finished();
  const Vec3 command(-0.1, 0.25, -0.4);
  const Vec3 tau(0.43, 0.51, 0.37);
  Eigen::MatrixXd ad, bd;
  discrete_jacobians(state, command, 0.05, tau, ad, bd);
  check_mat_near("Ad vs central FD", ad, central_jacobian_state(state, command, 0.05, tau), 2e-9);
  check_mat_near("Bd vs central FD", bd, central_jacobian_command(state, command, 0.05, tau), 2e-9);
}

static void test_augment_delay_model_structure() {
  Eigen::MatrixXd ad = Eigen::MatrixXd::Identity(6, 6);
  Eigen::MatrixXd bd = Eigen::MatrixXd::Zero(6, 3);
  for (int r = 0; r < 6; ++r)
    for (int c = 0; c < 3; ++c) bd(r, c) = r * 3 + c;  // 已知非零值
  Eigen::MatrixXd az, bz;
  augment_delay_model(ad, bd, 7, az, bz);
  CHECK(az.rows() == 27 && az.cols() == 27);
  CHECK(bz.rows() == 27 && bz.cols() == 3);

  Eigen::VectorXd z = Eigen::VectorXd::Zero(27);
  for (int i = 0; i < 21; ++i) z(6 + i) = i;  // history 部分 0..20
  const Vec3 command(30.0, 31.0, 32.0);
  const Eigen::VectorXd next = az * z + bz * command;

  check_mat_near("x block receives bd*h0", next.head<6>(), bd * z.segment<3>(6), 1e-14);
  // history 左移：next.h[0..5] == z.h[1..6]
  for (int k = 0; k < 6; ++k)
    check_near("history shift", (next.segment<3>(6 + 3 * k) - z.segment<3>(9 + 3 * k)).norm(), 0.0,
               1e-14);
  check_near("newest history == command", (next.tail<3>() - command).norm(), 0.0, 1e-14);
}

static void test_condense_ltv_matches_stepwise() {
  std::mt19937 rng(7);
  std::normal_distribution<double> dist(0.0, 1.0);
  const int horizon = 4;
  const int state_size = 9;
  const int input_size = 3;
  std::vector<Eigen::MatrixXd> a(horizon), b(horizon);
  for (int k = 0; k < horizon; ++k) {
    a[k] = Eigen::MatrixXd::Identity(state_size, state_size) + 0.01 * Eigen::MatrixXd::NullaryExpr(
        state_size, state_size, [&]() { return dist(rng); });
    b[k] = 0.02 * Eigen::MatrixXd::NullaryExpr(state_size, input_size, [&]() { return dist(rng); });
  }
  Eigen::VectorXd z0(state_size), controls(input_size * horizon);
  for (int i = 0; i < state_size; ++i) z0(i) = dist(rng);
  for (int i = 0; i < input_size * horizon; ++i) controls(i) = dist(rng);

  Eigen::MatrixXd phi, gamma;
  condense_ltv(a, b, 6, phi, gamma);

  // 逐步 LTV 递推参考。
  Eigen::VectorXd z = z0;
  Eigen::VectorXd expected(6 * horizon);
  for (int k = 0; k < horizon; ++k) {
    z = a[k] * z + b[k] * controls.segment<3>(input_size * k);
    expected.segment<6>(6 * k) = z.head<6>();
  }
  check_mat_near("condensed prediction", phi * z0 + gamma * controls, expected, 1e-12);
}

static void test_first_difference_structure() {
  const Eigen::MatrixXd d = first_difference(3);
  CHECK(d.rows() == 9 && d.cols() == 9);
  const Eigen::MatrixXd expected = [] {
    Eigen::MatrixXd m = Eigen::MatrixXd::Zero(9, 9);
    m.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
    m.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity();
    m.block<3, 3>(3, 0) = -Eigen::Matrix3d::Identity();
    m.block<3, 3>(6, 6) = Eigen::Matrix3d::Identity();
    m.block<3, 3>(6, 3) = -Eigen::Matrix3d::Identity();
    return m;
  }();
  check_mat_near("first difference", d, expected, 0.0);
}

static void test_delay_first_impact() {
  Eigen::MatrixXd ad = Eigen::MatrixXd::Identity(6, 6);
  Eigen::MatrixXd bd = Eigen::MatrixXd::Zero(6, 3);
  bd(3, 0) = 1.0;  // 速度通道被命令直接驱动
  Eigen::MatrixXd az, bz;
  augment_delay_model(ad, bd, 7, az, bz);
  const int horizon = 8;
  std::vector<Eigen::MatrixXd> a(horizon, az), b(horizon, bz);
  Eigen::MatrixXd phi, gamma;
  condense_ltv(a, b, 6, phi, gamma);
  // u[0] 应在 x[8]（第 7 个状态块）首次作用。
  for (int k = 0; k < 7; ++k)
    check_near("control before delay", gamma.block(6 * k, 0, 6, 3).norm(), 0.0, 1e-12);
  CHECK(gamma.block(6 * 7, 0, 6, 3).norm() > 1e-12);
}

static void test_zero_equilibrium_hessian_psd() {
  const BodyLtvMpcConfig cfg;
  const int N = cfg.horizon;
  const int nu = 3 * N;

  Eigen::MatrixXd ad, bd, az, bz;
  discrete_jacobians(Vec6::Zero(), Vec3::Zero(), cfg.dt, cfg.tau, ad, bd);
  augment_delay_model(ad, bd, cfg.delay_steps, az, bz);
  std::vector<Eigen::MatrixXd> a(N, az), b(N, bz);
  Eigen::MatrixXd phi, gamma;
  condense_ltv(a, b, 6, phi, gamma);

  Eigen::MatrixXd qbar = Eigen::MatrixXd::Zero(6 * N, 6 * N);
  Eigen::MatrixXd rbar = Eigen::MatrixXd::Zero(nu, nu);
  Eigen::MatrixXd rdbar = Eigen::MatrixXd::Zero(nu, nu);
  for (int k = 0; k < N; ++k) {
    const Eigen::Matrix<double, 6, 1>& w = (k + 1 == N) ? cfg.q_terminal : cfg.q;
    qbar.block<6, 6>(6 * k, 6 * k) = w.asDiagonal();
    rbar.block<3, 3>(3 * k, 3 * k) = cfg.r.asDiagonal();
    rdbar.block<3, 3>(3 * k, 3 * k) = cfg.r_delta.asDiagonal();
  }
  const Eigen::MatrixXd dmat = first_difference(N);
  Eigen::MatrixXd h =
      2.0 * (gamma.transpose() * qbar * gamma + rbar + dmat.transpose() * rdbar * dmat);
  h = 0.5 * (h + h.transpose());

  CHECK((h - h.transpose()).cwiseAbs().maxCoeff() < 1e-12);
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(h);
  CHECK(eig.eigenvalues().minCoeff() > 0.0);
}

static void test_zero_equilibrium_solve() {
  const BodyLtvMpcConfig cfg;
  BodyLtvMpc mpc(cfg);
  mpc.reset(Vec3::Zero());
  const BodyLtvMpcResult result = mpc.solve(Vec6::Zero(), zero_reference(cfg.horizon));
  CHECK(result.acceptable);
  CHECK(!result.fallback);
  CHECK(result.command.norm() < 2e-6);
}

static void test_command_bounds() {
  const BodyLtvMpcConfig cfg;
  BodyLtvMpc mpc(cfg);
  mpc.reset(Vec3::Zero());
  BodyLtvReference ref = zero_reference(cfg.horizon);
  ref.states.block(0, 0, cfg.horizon + 1, 2).setConstant(10.0);  // 大位置误差
  const BodyLtvMpcResult result = mpc.solve(Vec6::Zero(), ref);
  CHECK(result.acceptable);
  for (int k = 0; k < 3; ++k)
    CHECK(std::abs(result.command(k)) <= cfg.command_abs(k) + 2e-5);
}

int main() {
  test_rotation_inverse();
  test_discrete_velocity_heading_analytic();
  test_discrete_position_matches_rk4();
  test_discrete_heading_unwrapped();
  test_complex_step_jacobians_match_central_difference();
  test_augment_delay_model_structure();
  test_condense_ltv_matches_stepwise();
  test_first_difference_structure();
  test_delay_first_impact();
  test_zero_equilibrium_hessian_psd();
  test_zero_equilibrium_solve();
  test_command_bounds();

  if (g_failures == 0) {
    std::printf("test_body_ltv_mpc_6d: all tests passed\n");
    return 0;
  }
  std::printf("test_body_ltv_mpc_6d: %d failure(s)\n", g_failures);
  return 1;
}
