#include "mvn_converter/Converter.h"

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hiros::mvn::Converter>());
  rclcpp::shutdown();
  exit(EXIT_SUCCESS);
}
