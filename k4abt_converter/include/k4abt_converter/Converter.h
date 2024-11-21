#ifndef hiros_k4abt_converter_Converter_h
#define hiros_k4abt_converter_Converter_h

// ROS dependencies
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// Custom external packages dependencies
#include "hiros_skeleton_msgs/msg/skeleton_group.hpp"
#include "skeletons/types.h"

#define BASH_MSG_RESET "\033[0m"
#define BASH_MSG_GREEN "\033[32m"

namespace hiros {
namespace k4abt {

class Converter : public rclcpp::Node {
 public:
  Converter();
  ~Converter();

 private:
  struct LinkProps {
    int id{-1};
    std::string name{};
    int parent_joint_id{};
    int child_joint_id{};
    bool has_orientation{};
  };

  struct Parameters {
    std::string input_topic{};
    std::string output_topic{};

    bool publish_skeleton_group{};
    bool publish_tfs{};

    bool publish_in_global_reference_frame{};
    std::string global_reference_frame{};

    double min_confidence{std::numeric_limits<double>::quiet_NaN()};

    std::map<int, std::string> joint_names{};
    std::vector<LinkProps> link_properties{};
  };

  template <typename T>
  bool getParam(const std::string& name, T& parameter) {
    declare_parameter<T>(name);
    return get_parameter(name, parameter);
  }

  void start();
  void stop() const;
  void configure();

  void getParams();
  void parseJointsConfig();
  void parseLinksConfig();
  void setupRosTopics();

  bool configureGlobalFrameConverter();
  void toGlobalReferenceFrame();
  bool toGlobalReferenceFrame(visualization_msgs::msg::Marker& marker) const;

  void fillSkeletonGroup();
  void addSkeletons();
  void addMarkers();
  void addLinks();
  void addBoundingBoxes();

  void publishSkeletonGroup();
  void publishTfs();

  bool empty(const visualization_msgs::msg::Marker& marker) const;
  int getJointId(const visualization_msgs::msg::Marker& marker) const;
  int getPersonId(const visualization_msgs::msg::Marker& marker) const;
  double getConfidence(const visualization_msgs::msg::Marker& marker) const;
  visualization_msgs::msg::Marker getMarker(const int& person_id,
                                            const int& sor_id) const;

  unsigned int nMarkers() const;
  unsigned int nLinks() const;
  geometry_msgs::msg::TransformStamped ks2tf(
      const std::string& name,
      const hiros::skeletons::types::KinematicState& ks) const;

  void callback(const visualization_msgs::msg::MarkerArray& msg);

  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_array_sub_{};
  rclcpp::Publisher<hiros_skeleton_msgs::msg::SkeletonGroup>::SharedPtr
      skel_group_pub_{};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_{};
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_{};

  bool tf_configured_{false};
  std::string src_frame_{};
  Parameters params_{};

  visualization_msgs::msg::MarkerArray marker_array_{};
  skeletons::types::SkeletonGroup skeleton_group_{};
};

}  // namespace k4abt
}  // namespace hiros

#endif
