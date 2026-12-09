#include <memory>

#include "cone_drive/cone_driver.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cone_drive::ConeDriver>());
  rclcpp::shutdown();
  return 0;
}