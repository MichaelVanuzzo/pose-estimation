#include "k4abt_converter/Converter.h"

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hiros::k4abt::Converter>());
  rclcpp::shutdown();
  exit(EXIT_SUCCESS);
}
