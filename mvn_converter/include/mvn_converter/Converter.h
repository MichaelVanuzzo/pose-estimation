// Original package by Mattia Guidolin (Hi-ROS), licensed under Apache-2.0.
// Modified by Michael Vanuzzo: adapted subscriptions to xsens_mvn_driver
// AngularSegmentKinematics / LinearSegmentKinematics messages and added frame override parameters.

#ifndef hiros_mvn_converter_Converter_h
#define hiros_mvn_converter_Converter_h

// ROS dependencies
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>

// Custom external packages dependencies
#include "hiros_skeleton_msgs/msg/stamped_skeleton.hpp"
#include "skeletons/types.h"
#include "xsens_mvn_driver/msg/angular_segment_kinematics.hpp"
#include "xsens_mvn_driver/msg/linear_segment_kinematics.hpp"

#define BASH_MSG_RESET "\033[0m"
#define BASH_MSG_GREEN "\033[32m"

namespace hiros {
namespace mvn {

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
  };

  struct Parameters {
    std::string angular_segment_kinematics_topic{};
    std::string linear_segment_kinematics_topic{};
    std::string output_topic{};

    bool publish_skeleton{};
    bool publish_tfs{};

    bool publish_in_global_reference_frame{};
    std::string global_reference_frame{};

    bool override_skeleton_frame{};
    std::string new_frame{};

    int skeleton_id{-1};

    std::map<long, std::string> joint_names{};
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
  void toGlobalReferenceFrame(
      hiros::skeletons::types::KinematicState& ks) const;
  bool toGlobalReferenceFrame(hiros::skeletons::types::Pose& pose) const;
  bool toGlobalReferenceFrame(hiros::skeletons::types::Vector3& vec) const;

  void fillSkeleton();
  void addMarkers();
  void addLinks();
  void addBoundingBoxes();

  void publish();
  void publishSkeleton();
  void publishTfs();

  unsigned int nMarkers() const;
  unsigned int nLinks() const;
  geometry_msgs::msg::TransformStamped ks2tf(
      const std::string& name,
      const hiros::skeletons::types::KinematicState& ks) const;

  void angularSegmentKinematicsCallback(
      const xsens_mvn_driver::msg::AngularSegmentKinematics& msg);
  void linearSegmentKinematicsCallback(
      const xsens_mvn_driver::msg::LinearSegmentKinematics& msg);

  rclcpp::Subscription<xsens_mvn_driver::msg::AngularSegmentKinematics>::
      SharedPtr angular_segment_kinematics_sub_{};
  rclcpp::Subscription<xsens_mvn_driver::msg::LinearSegmentKinematics>::
      SharedPtr linear_segment_kinematics_sub_{};
  rclcpp::Publisher<hiros_skeleton_msgs::msg::StampedSkeleton>::SharedPtr
      stamped_skeleton_pub_{};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_{};
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_{};

  bool tf_configured_{false};
  Parameters params_{};

  xsens_mvn_driver::msg::AngularSegmentKinematics angular_segment_kinematics_{};
  xsens_mvn_driver::msg::LinearSegmentKinematics linear_segment_kinematics_{};
  skeletons::types::Skeleton skeleton_{};
};

}  // namespace mvn
}  // namespace hiros

#endif
