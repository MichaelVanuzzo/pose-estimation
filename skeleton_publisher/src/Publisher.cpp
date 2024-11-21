// ROS dependencies
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// Custom external packages dependencies
#include "skeletons/utils.h"

// Internal dependencies
#include "skeleton_publisher/Publisher.h"

const std::string k_bash_msg_reset{"\033[0m"};
const std::string k_bash_msg_green{"\033[32m"};

const std::map<std::string, hiros::skeleton::Publisher::Criterion>
    hiros::skeleton::Publisher::k_name_to_criterion_map{
        {{"invalid", hiros::skeleton::Publisher::Criterion::invalid},
         {"match_id", hiros::skeleton::Publisher::Criterion::match_id},
         {"closest_to", hiros::skeleton::Publisher::Criterion::closest_to},
         {"at_pos", hiros::skeleton::Publisher::Criterion::at_pos},
         {"max_id", hiros::skeleton::Publisher::Criterion::max_id},
         {"max_conf", hiros::skeleton::Publisher::Criterion::max_conf},
         {"max_markers", hiros::skeleton::Publisher::Criterion::max_markers},
         {"max_links", hiros::skeleton::Publisher::Criterion::max_links},
         {"min_id", hiros::skeleton::Publisher::Criterion::min_id},
         {"min_conf", hiros::skeleton::Publisher::Criterion::min_conf},
         {"min_markers", hiros::skeleton::Publisher::Criterion::min_markers},
         {"min_links", hiros::skeleton::Publisher::Criterion::min_links},
         {"among_ids", hiros::skeleton::Publisher::Criterion::among_ids}}};

const std::map<hiros::skeleton::Publisher::Criterion,
               void (hiros::skeleton::Publisher::*)()>
    hiros::skeleton::Publisher::k_criterion_to_function_map{{
        {hiros::skeleton::Publisher::Criterion::invalid,
         &hiros::skeleton::Publisher::invalid},
        {hiros::skeleton::Publisher::Criterion::match_id,
         &hiros::skeleton::Publisher::matchId},
        {hiros::skeleton::Publisher::Criterion::closest_to,
         &hiros::skeleton::Publisher::closestTo},
        {hiros::skeleton::Publisher::Criterion::at_pos,
         &hiros::skeleton::Publisher::atPos},
        {hiros::skeleton::Publisher::Criterion::max_id,
         &hiros::skeleton::Publisher::maxId},
        {hiros::skeleton::Publisher::Criterion::max_conf,
         &hiros::skeleton::Publisher::maxConf},
        {hiros::skeleton::Publisher::Criterion::max_markers,
         &hiros::skeleton::Publisher::maxMarkers},
        {hiros::skeleton::Publisher::Criterion::max_links,
         &hiros::skeleton::Publisher::maxLinks},
        {hiros::skeleton::Publisher::Criterion::min_id,
         &hiros::skeleton::Publisher::minId},
        {hiros::skeleton::Publisher::Criterion::min_conf,
         &hiros::skeleton::Publisher::minConf},
        {hiros::skeleton::Publisher::Criterion::min_markers,
         &hiros::skeleton::Publisher::minMarkers},
        {hiros::skeleton::Publisher::Criterion::min_links,
         &hiros::skeleton::Publisher::minLinks},
        {hiros::skeleton::Publisher::Criterion::among_ids,
         &hiros::skeleton::Publisher::amongIds},
    }};

hiros::skeleton::Publisher::Publisher() : Node("hiros_skeleton_publisher") {
  start();
}

hiros::skeleton::Publisher::~Publisher() { stop(); }

void hiros::skeleton::Publisher::start() {
  configure();

  RCLCPP_INFO_STREAM(get_logger(),
                     k_bash_msg_green << "Running" << k_bash_msg_reset);
}

void hiros::skeleton::Publisher::stop() const {
  RCLCPP_INFO_STREAM(get_logger(),
                     k_bash_msg_green << "Stopped" << k_bash_msg_reset);

  rclcpp::shutdown();
}

void hiros::skeleton::Publisher::configure() {
  getParams();
  setupRosTopics();

  if (params_.criterion == Criterion::closest_to) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  }

  if (params_.publish_tfs) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }
}

void hiros::skeleton::Publisher::getParams() {
  getParam("input_topic", params_.input_topic);
  getParam("output_topic", params_.output_topic);

  std::string criterion{};
  getParam("criterion", criterion);
  params_.criterion = k_name_to_criterion_map.count(criterion) > 0
                          ? k_name_to_criterion_map.at(criterion)
                          : Criterion::invalid;
  if (params_.criterion == Criterion::invalid) {
    RCLCPP_FATAL_STREAM(get_logger(),
                        "Invalid criterion '" << criterion << "'. Closing");
    exit(EXIT_FAILURE);
  }

  getParam("id", params_.id);
  getParam("frame", params_.frame);
  getParam("idx", params_.idx);
  getParam("ids", params_.ids);

  getParam("publish_tfs", params_.publish_tfs);

  getParam("skeleton_id", params_.skeleton_id);
}

void hiros::skeleton::Publisher::setupRosTopics() {
  sub_ = create_subscription<hiros_skeleton_msgs::msg::SkeletonGroup>(
      params_.input_topic, 10,
      std::bind(&Publisher::callback, this, std::placeholders::_1));

  pub_ = create_publisher<hiros_skeleton_msgs::msg::StampedSkeleton>(
      params_.output_topic, 10);
}

void hiros::skeleton::Publisher::invalid() {
  std::cerr << "Invalid criterion" << std::endl;
}

void hiros::skeleton::Publisher::matchId() {
  auto it{std::find_if(input_skeleton_group_.skeletons.begin(),
                       input_skeleton_group_.skeletons.end(),
                       [&](const auto& sk) { return sk.id == params_.id; })};

  output_skeleton_ = (it != input_skeleton_group_.skeletons.end())
                         ? *it
                         : hiros::skeletons::types::Skeleton{};
}

void hiros::skeleton::Publisher::closestTo() {
  try {
    auto tf{tf_buffer_->lookupTransform(input_skeleton_group_.frame,
                                        params_.frame, tf2::TimePointZero)};

    output_skeleton_ = *std::min_element(
        input_skeleton_group_.skeletons.begin(),
        input_skeleton_group_.skeletons.end(),
        [&](const auto& lhs, const auto& rhs) {
          return skeletons::utils::distance(
                     skeletons::utils::centroid(lhs).pose.position,
                     skeletons::utils::toStruct(tf.transform.translation)) <
                 skeletons::utils::distance(
                     skeletons::utils::centroid(rhs).pose.position,
                     skeletons::utils::toStruct(tf.transform.translation));
        });
  } catch (tf2::TransformException& ex) {
    output_skeleton_ = {};
  }
}

void hiros::skeleton::Publisher::atPos() {
  auto idx{std::clamp(static_cast<unsigned long>(params_.idx), 0ul,
                      input_skeleton_group_.skeletons.size() - 1)};

  output_skeleton_ = input_skeleton_group_.skeletons.at(idx);
}

void hiros::skeleton::Publisher::maxId() {
  output_skeleton_ = *std::max_element(
      input_skeleton_group_.skeletons.begin(),
      input_skeleton_group_.skeletons.end(),
      [](const auto& lhs, const auto& rhs) { return lhs.id < rhs.id; });
}

void hiros::skeleton::Publisher::maxConf() {
  output_skeleton_ = *std::max_element(input_skeleton_group_.skeletons.begin(),
                                       input_skeleton_group_.skeletons.end(),
                                       [](const auto& lhs, const auto& rhs) {
                                         return lhs.confidence < rhs.confidence;
                                       });
}

void hiros::skeleton::Publisher::maxMarkers() {
  output_skeleton_ =
      *std::max_element(input_skeleton_group_.skeletons.begin(),
                        input_skeleton_group_.skeletons.end(),
                        [](const auto& lhs, const auto& rhs) {
                          return lhs.markers.size() < rhs.markers.size();
                        });
}

void hiros::skeleton::Publisher::maxLinks() {
  output_skeleton_ =
      *std::max_element(input_skeleton_group_.skeletons.begin(),
                        input_skeleton_group_.skeletons.end(),
                        [](const auto& lhs, const auto& rhs) {
                          return lhs.links.size() < rhs.links.size();
                        });
}

void hiros::skeleton::Publisher::minId() {
  output_skeleton_ = *std::min_element(
      input_skeleton_group_.skeletons.begin(),
      input_skeleton_group_.skeletons.end(),
      [](const auto& lhs, const auto& rhs) { return lhs.id < rhs.id; });
}

void hiros::skeleton::Publisher::minConf() {
  output_skeleton_ = *std::min_element(input_skeleton_group_.skeletons.begin(),
                                       input_skeleton_group_.skeletons.end(),
                                       [](const auto& lhs, const auto& rhs) {
                                         return lhs.confidence < rhs.confidence;
                                       });
}

void hiros::skeleton::Publisher::minMarkers() {
  output_skeleton_ =
      *std::min_element(input_skeleton_group_.skeletons.begin(),
                        input_skeleton_group_.skeletons.end(),
                        [](const auto& lhs, const auto& rhs) {
                          return lhs.markers.size() < rhs.markers.size();
                        });
}

void hiros::skeleton::Publisher::minLinks() {
  output_skeleton_ =
      *std::min_element(input_skeleton_group_.skeletons.begin(),
                        input_skeleton_group_.skeletons.end(),
                        [](const auto& lhs, const auto& rhs) {
                          return lhs.links.size() < rhs.links.size();
                        });
}

void hiros::skeleton::Publisher::amongIds() {
  auto it{std::find_if(
      input_skeleton_group_.skeletons.begin(),
      input_skeleton_group_.skeletons.end(), [&](const auto& sk) {
        return std::find(params_.ids.begin(), params_.ids.end(), sk.id) !=
               params_.ids.end();
      })};

  output_skeleton_ = (it != input_skeleton_group_.skeletons.end())
                         ? *it
                         : hiros::skeletons::types::Skeleton{};
}

geometry_msgs::msg::TransformStamped hiros::skeleton::Publisher::ks2tf(
    const std::string& t_name,
    const hiros::skeletons::types::KinematicState& t_ks) const {
  geometry_msgs::msg::TransformStamped tf{};

  tf.header.frame_id = output_skeleton_.frame;
  tf.header.stamp =
      rclcpp::Time{static_cast<long>(output_skeleton_.time * 1e9)};
  tf.child_frame_id = t_name;
  tf.transform.translation =
      skeletons::utils::isNaN(t_ks.pose.position)
          ? geometry_msgs::msg::Vector3{}
          : skeletons::utils::toVector3Msg(t_ks.pose.position);
  tf.transform.rotation = skeletons::utils::isNaN(t_ks.pose.orientation)
                              ? geometry_msgs::msg::Quaternion{}
                              : skeletons::utils::toMsg(t_ks.pose.orientation);

  return tf;
}

void hiros::skeleton::Publisher::extractSkeleton() {
  std::invoke(k_criterion_to_function_map.at(params_.criterion), *this);
  output_skeleton_.id = params_.skeleton_id;
}

void hiros::skeleton::Publisher::publishSkeleton() {
  if (!output_skeleton_.markers.empty() || !output_skeleton_.links.empty()) {
    pub_->publish(skeletons::utils::toStampedMsg(output_skeleton_));
  }
}

void hiros::skeleton::Publisher::publishTfs() {
  if (params_.publish_tfs) {
    for (const auto& marker : output_skeleton_.markers) {
      if (!skeletons::utils::isNaN(marker.center.pose)) {
        tf_broadcaster_->sendTransform(ks2tf(
            output_skeleton_.frame + "_" + std::to_string(output_skeleton_.id) +
                "_m" + std::to_string(marker.id),
            marker.center));
      }
    }
    for (const auto& link : output_skeleton_.links) {
      if (!skeletons::utils::isNaN(link.center.pose)) {
        tf_broadcaster_->sendTransform(ks2tf(
            output_skeleton_.frame + "_" + std::to_string(output_skeleton_.id) +
                "_l" + std::to_string(link.id),
            link.center));
      }
    }
  }
}

void hiros::skeleton::Publisher::callback(
    const hiros_skeleton_msgs::msg::SkeletonGroup& msg) {
  if (!rclcpp::ok()) {
    stop();
    exit(EXIT_FAILURE);
  }

  if (!msg.skeletons.empty()) {
    input_skeleton_group_ = skeletons::utils::toStruct(msg);
    extractSkeleton();
    publishSkeleton();
    publishTfs();
  }
}
