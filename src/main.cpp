#include "rt_hmp_experiment/Controller.h"

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ral::Controller>());
  rclcpp::shutdown();
  exit(EXIT_SUCCESS);
}
