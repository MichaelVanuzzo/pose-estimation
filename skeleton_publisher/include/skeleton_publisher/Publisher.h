#ifndef hiros_skeleton_publisher_Publisher_h
#define hiros_skeleton_publisher_Publisher_h

// ROS dependencies
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>

// Custom external packages dependencies
#include "hiros_skeleton_msgs/msg/skeleton_group.hpp"
#include "hiros_skeleton_msgs/msg/stamped_skeleton.hpp"
#include "skeletons/types.h"

namespace hiros {
namespace skeleton {

class Publisher : public rclcpp::Node {
 public:
  Publisher();
  ~Publisher();

  enum class Criterion {
    invalid,
    match_id,
    closest_to,
    at_pos,
    max_id,
    max_conf,
    max_markers,
    max_links,
    min_id,
    min_conf,
    min_markers,
    min_links,
    among_ids
  };

 private:
  static const std::map<std::string, Criterion> k_name_to_criterion_map;
  static const std::map<Criterion, void (Publisher::*)()>
      k_criterion_to_function_map;

  struct Parameters {
    std::string input_topic{};
    std::string output_topic{};

    Criterion criterion{};

    int id{};
    std::string frame{};
    int idx{};
    std::vector<long> ids{};  // long required by declare_parameter()

    bool publish_tfs{};

    int skeleton_id{-1};
  };

  template <typename T>
  bool getParam(const std::string& name, T& param) {
    declare_parameter<T>(name, param);
    return get_parameter(name, param);
  }

  void start();
  void stop() const;
  void configure();

  void getParams();
  void setupRosTopics();

  void invalid();
  void matchId();
  void closestTo();
  void atPos();
  void maxId();
  void maxConf();
  void maxMarkers();
  void maxLinks();
  void minId();
  void minConf();
  void minMarkers();
  void minLinks();
  void amongIds();

  geometry_msgs::msg::TransformStamped ks2tf(
      const std::string& name,
      const hiros::skeletons::types::KinematicState& ks) const;

  void extractSkeleton();
  void publishSkeleton();
  void publishTfs();

  void callback(const hiros_skeleton_msgs::msg::SkeletonGroup& msg);

  rclcpp::Subscription<hiros_skeleton_msgs::msg::SkeletonGroup>::SharedPtr
      sub_{};
  rclcpp::Publisher<hiros_skeleton_msgs::msg::StampedSkeleton>::SharedPtr
      pub_{};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_{};
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_{};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_{};

  Parameters params_{};

  skeletons::types::SkeletonGroup input_skeleton_group_{};
  skeletons::types::Skeleton output_skeleton_{};
};

}  // namespace skeleton
}  // namespace hiros

#endif
