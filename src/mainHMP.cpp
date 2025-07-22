#include "rt_hmp_experiment/ControllerHMP.h"

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ral::ControllerHMP>());
  rclcpp::shutdown();
  exit(EXIT_SUCCESS);
}
