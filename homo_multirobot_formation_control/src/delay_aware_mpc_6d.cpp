#include "homo_multirobot_formation_control/delay_aware_mpc_6d.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include <osqp/osqp.h>
#include <unsupported/Eigen/KroneckerProduct>

namespace formation_control {
namespace {
using Vec6 = Eigen::Matrix<double, 6, 1>;

struct CscMatrix {
	std::vector<c_float>	x;
	std::vector<c_int>	i, p;
	csc *			value{ nullptr };
	explicit CscMatrix(const Eigen::MatrixXd& m, bool upper)
	{
		p.reserve(m.cols() + 1); p.push_back(0);
		for (int col = 0; col < m.cols(); ++col) {
			for (int row = 0; row < m.rows(); ++row) {
				if ((!upper || row <= col) && std::abs(m(row, col)) > 1e-12) {
					i.push_back(row); x.push_back(static_cast<c_float>(m(row, col)));
				}
			}
			p.push_back(static_cast<c_int>(x.size()));
		}
		value = csc_matrix(m.rows(), m.cols(), static_cast<c_int>(x.size()), x.data(), i.data(), p.data());
	}
	~CscMatrix()
	{
		if (value) c_free(value);
	}
};

double wrap(double value)
{
	return std::atan2(std::sin(value), std::cos(value));
}
}

bool MpcSolveResult::acceptable() const
{
	return status == OSQP_SOLVED || status == OSQP_SOLVED_INACCURATE;
}

struct DelayAwareMpc6D::SolverCache {
	std::unique_ptr<CscMatrix>	p, a;
	Eigen::MatrixXd			phi, gamma, qbar, dmat, slew_weight;
	Eigen::MatrixXd			hessian, constraint_matrix;
	int				state_size{ 0 };
	int				command_size{ 0 };
	OSQPData			data{};
	OSQPSettings			settings{};
	OSQPWorkspace *			work{ nullptr };
	std::vector<c_float>		warm;
	~SolverCache()
	{
		if (work) osqp_cleanup(work);
	}
};

MapPolygonTargetSelector::MapPolygonTargetSelector(int m_p, double radius, double tol) : tol_(tol)
{
	if (m_p <= 0 || radius <= 0.0 || tol < 0.0) throw std::invalid_argument("invalid map polygon");
	for (int i = 0; i < m_p; ++i) {
		double a = 2.0 * M_PI * i / m_p; offsets_.emplace_back(radius * std::cos(a), radius * std::sin(a), 0.0);
	}
}
int MapPolygonTargetSelector::select(const Vec6& leader, const Vec6& follower)
{
	int best = target_index_; double best_d = std::numeric_limits<double>::infinity();

	for (int i = 0; i < static_cast<int>(offsets_.size()); ++i) {
		double d = (follower.head<2>() - leader.head<2>() - offsets_[i].head<2>()).norm(); if (d < best_d) {
			best_d = d; best = i;
		}
	}
	double cur = (follower.head<2>() - leader.head<2>() - offsets_[target_index_].head<2>()).norm();

	if (best != target_index_ && best_d + tol_ < cur) target_index_ = best;
	return target_index_;
}

DelayAwareMpc6D::DelayAwareMpc6D(const Config& config) : config_(config)
{
	if (config_.dt <= 0.0 || config_.delay_steps < 0 || config_.horizon <= 0 || (config_.tau.array() <= 0.0).any() || (config_.input_min.array() > config_.input_max.array()).any()) throw std::invalid_argument("invalid MPC config");
	reset(Eigen::Vector3d::Zero());
}
void DelayAwareMpc6D::reset(const Eigen::Vector3d& command_map)
{
	history_.assign(config_.delay_steps, command_map);
}
void DelayAwareMpc6D::push_applied_command(const Eigen::Vector3d& command_map)
{
	if (config_.delay_steps) {
		history_.pop_front(); history_.push_back(command_map);
	}
}
DelayAwareMpc6D::~DelayAwareMpc6D() = default;

MpcSolveResult DelayAwareMpc6D::solve(const Vec6& follower, const Vec6& leader, const Eigen::Vector3d& offset)
{
	const int d = config_.delay_steps, n = 6 + 3 * d, nu = 3 * config_.horizon;

	if (!cache_) cache_ = std::make_unique<SolverCache>();
	auto& cache = *cache_;

	if (cache.phi.size() == 0) {
		Eigen::MatrixXd ad = Eigen::MatrixXd::Zero(6, 6), bd = Eigen::MatrixXd::Zero(6, 3);
		for (int k = 0; k < 3; ++k) {
			double e = std::exp(-config_.dt / config_.tau(k)); ad(k, k) = 1; ad(k, k + 3) = config_.tau(k) * (1 - e); ad(k + 3, k + 3) = e; bd(k, k) = config_.dt - config_.tau(k) * (1 - e); bd(k + 3, k) = 1 - e;
		}
		Eigen::MatrixXd az = Eigen::MatrixXd::Zero(n, n), bz = Eigen::MatrixXd::Zero(n, 3); az.topLeftCorner(6, 6) = ad;
		if (d == 0) {
			bz.topRows(6) = bd;
		} else {
			az.block(0, 6, 6, 3) = bd; for (int k = 0; k < d - 1; ++k) az.block(6 + 3 * k, 9 + 3 * k, 3, 3) = Eigen::Matrix3d::Identity(); bz.bottomRows(3) = Eigen::Matrix3d::Identity();
		}
		Eigen::MatrixXd phi = Eigen::MatrixXd::Zero(6 * config_.horizon, n), gamma = Eigen::MatrixXd::Zero(6 * config_.horizon, nu);
		Eigen::MatrixXd a_pow = Eigen::MatrixXd::Identity(n, n);
		for (int k = 0; k < config_.horizon; ++k) {
			a_pow = az * a_pow; phi.block(6 * k, 0, 6, n) = a_pow.topRows(6); for (int j = 0; j <= k; ++j) {
				Eigen::MatrixXd p = Eigen::MatrixXd::Identity(n, n); for (int r = 0; r < k - j; ++r) p = az * p; gamma.block(6 * k, 3 * j, 6, 3) = (p * bz).topRows(6);
			}
		}
		Eigen::MatrixXd qbar = Eigen::MatrixXd::Zero(6 * config_.horizon, 6 * config_.horizon); for (int k = 0; k < config_.horizon; ++k) qbar.block<6, 6>(6 * k, 6 * k) = ((k + 1) == config_.horizon?config_.q_terminal:config_.q).asDiagonal();
		Eigen::MatrixXd dmat = Eigen::MatrixXd::Zero(nu, nu); for (int k = 0; k < config_.horizon; ++k) {
			dmat.block<3, 3>(3 * k, 3 * k) = Eigen::Matrix3d::Identity(); if (k) dmat.block<3, 3>(3 * k, 3 * (k - 1)) = -Eigen::Matrix3d::Identity();
		}
		Eigen::MatrixXd slew_weight = Eigen::MatrixXd::Zero(nu, nu); for (int k = 0; k < config_.horizon; ++k) slew_weight.block<3, 3>(3 * k, 3 * k) = config_.r_slew.asDiagonal();
		Eigen::MatrixXd h = gamma.transpose() * qbar * gamma; for (int k = 0; k < config_.horizon; ++k) h.block<3, 3>(3 * k, 3 * k) += config_.r.asDiagonal(); h += dmat.transpose() * slew_weight * dmat;
		Eigen::MatrixXd amat(2 * nu, nu); amat.topRows(nu) = Eigen::MatrixXd::Identity(nu, nu); amat.bottomRows(nu) = dmat;
		cache.phi = std::move(phi); cache.gamma = std::move(gamma); cache.qbar = std::move(qbar); cache.dmat = std::move(dmat); cache.slew_weight = std::move(slew_weight); cache.hessian = std::move(h); cache.constraint_matrix = std::move(amat); cache.state_size = n; cache.command_size = nu;
	}
	Eigen::VectorXd z(n); z.head(6) = follower; for (int k = 0; k < d; ++k) z.segment<3>(6 + 3 * k) = history_[k];
	Eigen::VectorXd ref(6 * config_.horizon); for (int k = 0; k < config_.horizon; ++k) {
		Vec6 r = leader; r.head<3>() += leader.tail<3>() * ((k + 1) * config_.dt); r.head<3>() += offset; ref.segment<6>(6 * k) = r;
	}
	Eigen::VectorXd linear = cache.gamma.transpose() * cache.qbar * (cache.phi * z - ref); Eigen::VectorXd shift = Eigen::VectorXd::Zero(nu); shift.head<3>() = -history_.back(); linear += cache.dmat.transpose() * cache.slew_weight * shift;
	Eigen::VectorXd lower(2 * nu), upper(2 * nu); for (int k = 0; k < config_.horizon; ++k) {
		lower.segment<3>(3 * k) = config_.input_min; upper.segment<3>(3 * k) = config_.input_max; lower.segment<3>(nu + 3 * k) = -config_.slew_max; upper.segment<3>(nu + 3 * k) = config_.slew_max;
	}
	lower.segment<3>(nu) += history_.back(); upper.segment<3>(nu) += history_.back();
	std::vector<c_float> q(nu), l(2 * nu), u(2 * nu); for (int i = 0; i < nu; ++i) q[i] = linear(i); for (int i = 0; i < 2 * nu; ++i) {
		l[i] = lower(i); u[i] = upper(i);
	}
	MpcSolveResult out; const auto start = std::chrono::steady_clock::now();

	if (!cache.work) {
		cache.p = std::make_unique<CscMatrix>(2 * cache.hessian, true); cache.a = std::make_unique<CscMatrix>(cache.constraint_matrix, false); cache.data.n = nu; cache.data.m = 2 * nu; cache.data.P = cache.p->value; cache.data.A = cache.a->value; cache.data.q = q.data(); cache.data.l = l.data(); cache.data.u = u.data(); osqp_set_default_settings(&cache.settings); cache.settings.verbose = false; cache.settings.eps_abs = config_.osqp_eps_abs; cache.settings.eps_rel = config_.osqp_eps_rel; cache.settings.max_iter = config_.osqp_max_iter; if (osqp_setup(&cache.work, &cache.data, &cache.settings) != 0) cache.work = nullptr; cache.warm.assign(nu, 0.0);
	}
	if (cache.work) {
		osqp_update_lin_cost(cache.work, q.data()); osqp_update_bounds(cache.work, l.data(), u.data()); osqp_warm_start_x(cache.work, cache.warm.data()); osqp_solve(cache.work); out.status = cache.work->info->status_val; if (out.acceptable()) {
			for (int i = 0; i < nu; ++i) cache.warm[i] = cache.work->solution->x[i]; for (int i = 0; i < 3; ++i) out.command_map(i) = cache.work->solution->x[i];
		}
	}
	out.solve_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count(); return out;
}
}  // namespace formation_control
