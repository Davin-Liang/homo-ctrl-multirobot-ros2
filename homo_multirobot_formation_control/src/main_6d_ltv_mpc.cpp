/// body 系航向耦合 LTV-MPC 编队控制节点入口。

#include <rclcpp/rclcpp.hpp>

#include "homo_multirobot_formation_control/formation_control_node_6d_ltv_mpc.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FormationController6DLtvMpc>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
