#pragma once

#include <deque>
#include <memory>
#include <vector>

#include <Eigen/Dense>

namespace formation_control {

struct MpcSolveResult {
  Eigen::Vector3d command_map{Eigen::Vector3d::Zero()};
  int status{0};
  double solve_ms{0.0};
  bool acceptable() const;
};

class MapPolygonTargetSelector {
public:
  MapPolygonTargetSelector(int m_p, double radius, double tol);
  int select(const Eigen::Matrix<double, 6, 1>& leader,
             const Eigen::Matrix<double, 6, 1>& follower);
  int target_index() const { return target_index_; }
  const Eigen::Vector3d& offset() const { return offsets_.at(target_index_); }
private:
  double tol_;
  int target_index_{0};
  std::vector<Eigen::Vector3d> offsets_;
};

class DelayAwareMpc6D {
public:
  struct Config {
    double dt{0.05};
    Eigen::Vector3d tau{0.43, 0.43, 0.43};
    int delay_steps{7};
    int horizon{20};
    Eigen::Matrix<double,6,1> q{(Eigen::Matrix<double,6,1>() << 32,32,16,4,4,2).finished()};
    Eigen::Matrix<double,6,1> q_terminal{(Eigen::Matrix<double,6,1>() << 120,120,60,14,14,7).finished()};
    Eigen::Vector3d r{0.18,0.18,0.10};
    Eigen::Vector3d r_slew{1.2,1.2,0.7};
    Eigen::Vector3d input_min{-0.45,-0.45,-0.8};
    Eigen::Vector3d input_max{0.45,0.45,0.8};
    Eigen::Vector3d slew_max{0.03,0.03,0.05};
    double osqp_eps_abs{1e-5};
    double osqp_eps_rel{1e-5};
    int osqp_max_iter{4000};
  };
  explicit DelayAwareMpc6D(const Config& config);
  ~DelayAwareMpc6D();
  void reset(const Eigen::Vector3d& command_map);
  void push_applied_command(const Eigen::Vector3d& command_map);
  int delay_steps() const { return config_.delay_steps; }
  const Eigen::Vector3d& oldest_delayed_command() const { return history_.front(); }
  MpcSolveResult solve(const Eigen::Matrix<double,6,1>& follower,
                       const Eigen::Matrix<double,6,1>& leader,
                       const Eigen::Vector3d& target_offset_map);
private:
  struct SolverCache;
  Config config_;
  std::deque<Eigen::Vector3d> history_;
  std::unique_ptr<SolverCache> cache_;
};
}  // namespace formation_control
