#include "homo_multirobot_formation_control/formation_control_node_6d_delay_mpc.hpp"
int main(int argc, char **argv)
{
	rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<FormationController6DDelayMpc>()); rclcpp::shutdown(); return 0;
}
