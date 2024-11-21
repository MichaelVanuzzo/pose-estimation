#include "skeleton_publisher/Publisher.h"

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hiros::skeleton::Publisher>());
  rclcpp::shutdown();
  exit(EXIT_SUCCESS);
}
