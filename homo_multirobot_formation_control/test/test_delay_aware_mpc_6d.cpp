#include <cassert>

#include "homo_multirobot_formation_control/delay_aware_mpc_6d.hpp"

int main()
{
  formation_control::DelayAwareMpc6D::Config cfg;
  cfg.dt = 0.05;
  cfg.delay_steps = 7;
  cfg.horizon = 20;
  formation_control::DelayAwareMpc6D mpc(cfg);
  assert(mpc.delay_steps() == 7);
  mpc.reset(Eigen::Vector3d::Zero());
  for (int i = 0; i < 7; ++i) mpc.push_applied_command(Eigen::Vector3d::Constant(i));
  assert(mpc.oldest_delayed_command()(0) == 0.0);
  formation_control::MapPolygonTargetSelector selector(4, 2.0, 0.1);
  Eigen::Matrix<double,6,1> leader=Eigen::Matrix<double,6,1>::Zero();
  Eigen::Matrix<double,6,1> follower=Eigen::Matrix<double,6,1>::Zero();
  follower(0)=-1.9; selector.select(leader,follower);
  assert((selector.offset()-Eigen::Vector3d(-2.0,0.0,0.0)).norm()<1e-12);
  mpc.reset(Eigen::Vector3d::Zero());
  auto zero=mpc.solve(Eigen::Matrix<double,6,1>::Zero(),leader,Eigen::Vector3d::Zero());
  assert(zero.acceptable()); assert(zero.command_map.norm()<1e-5);
  follower(0)=1.0; auto correction=mpc.solve(follower,leader,Eigen::Vector3d::Zero());
  assert(correction.acceptable()); assert(correction.command_map(0)<0.0);
}
