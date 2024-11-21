// ROS dependencies
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// Custom external packages dependencies
#include "skeletons/utils.h"

// Internal dependencies
#include "k4abt_converter/Converter.h"

hiros::k4abt::Converter::Converter() : Node("hiros_k4abt_converter") {
  start();
}

hiros::k4abt::Converter::~Converter() { stop(); }

void hiros::k4abt::Converter::start() {
  configure();

  RCLCPP_INFO_STREAM(get_logger(),
                     BASH_MSG_GREEN << "Running" << BASH_MSG_RESET);
}

void hiros::k4abt::Converter::stop() const {
  RCLCPP_INFO_STREAM(get_logger(),
                     BASH_MSG_GREEN << "Stopped" << BASH_MSG_RESET);

  rclcpp::shutdown();
}

void hiros::k4abt::Converter::configure() {
  getParams();
  setupRosTopics();

  if (params_.publish_tfs) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  if (params_.publish_in_global_reference_frame) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    auto clk{rclcpp::Clock()};

    while (!tf_buffer_->_frameExists(params_.global_reference_frame)) {
      RCLCPP_WARN_STREAM_THROTTLE(get_logger(), clk, 2000,
                                  "Cannot find global reference frame <"
                                      << params_.global_reference_frame << ">");
    }
  }
}

void hiros::k4abt::Converter::getParams() {
  getParam("input_topic", params_.input_topic);
  getParam("output_topic", params_.output_topic);
  getParam("publish_skeleton_group", params_.publish_skeleton_group);
  getParam("publish_tfs", params_.publish_tfs);
  getParam("publish_in_global_reference_frame",
           params_.publish_in_global_reference_frame);
  getParam("global_reference_frame", params_.global_reference_frame);
  getParam("min_confidence", params_.min_confidence);

  parseJointsConfig();
  parseLinksConfig();
}

void hiros::k4abt::Converter::parseJointsConfig() {
  std::vector<std::string> joints{};
  getParam("joints", joints);

  int id{};
  std::string name{};
  for (const auto& joint : joints) {
    getParam(joint + ".id", id);
    getParam(joint + ".name", name);
    params_.joint_names.emplace(id, name);
  }
}

void hiros::k4abt::Converter::parseLinksConfig() {
  std::vector<std::string> links{};
  getParam("links", links);

  LinkProps lp{};
  for (const auto& link : links) {
    getParam(link + ".id", lp.id);
    getParam(link + ".name", lp.name);
    getParam(link + ".parent_joint_id", lp.parent_joint_id);
    getParam(link + ".child_joint_id", lp.child_joint_id);
    getParam(link + ".has_orientation", lp.has_orientation);
    params_.link_properties.push_back(lp);
  }
}

void hiros::k4abt::Converter::setupRosTopics() {
  marker_array_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      params_.input_topic, 10,
      std::bind(&Converter::callback, this, std::placeholders::_1));

  if (params_.publish_skeleton_group) {
    skel_group_pub_ = create_publisher<hiros_skeleton_msgs::msg::SkeletonGroup>(
        params_.output_topic, 10);
  }
}

bool hiros::k4abt::Converter::configureGlobalFrameConverter() {
  if (!tf_configured_) {
    if (params_.publish_in_global_reference_frame) {
      auto clk{rclcpp::Clock()};

      while (!tf_buffer_->_frameExists(
          marker_array_.markers.front().header.frame_id)) {
        RCLCPP_WARN_STREAM_THROTTLE(
            get_logger(), clk, 2000,
            "Cannot find tf between <"
                << marker_array_.markers.front().header.frame_id << "> and <"
                << params_.global_reference_frame << ">. Unable to continue");
      }
    }

    tf_configured_ = true;
  }

  return tf_configured_;
}

void hiros::k4abt::Converter::toGlobalReferenceFrame() {
  src_frame_ = marker_array_.markers.front().header.frame_id;

  if (params_.publish_in_global_reference_frame && tf_configured_) {
    skeleton_group_.frame = params_.global_reference_frame;

    for (auto& marker : marker_array_.markers) {
      toGlobalReferenceFrame(marker);
    }
  } else {
    skeleton_group_.frame = src_frame_;
  }
}

bool hiros::k4abt::Converter::toGlobalReferenceFrame(
    visualization_msgs::msg::Marker& marker) const {
  if (!tf_buffer_->canTransform(params_.global_reference_frame, src_frame_,
                                tf2::TimePointZero)) {
    return false;
  }

  geometry_msgs::msg::PoseStamped ps{};
  ps.header.frame_id = src_frame_;
  ps.pose = marker.pose;

  marker.pose = tf_buffer_->transform(ps, params_.global_reference_frame).pose;
  return true;
}

void hiros::k4abt::Converter::fillSkeletonGroup() {
  skeleton_group_.time = now().seconds();
  skeleton_group_.skeletons.clear();

  addSkeletons();
  addMarkers();
  addLinks();
  addBoundingBoxes();
}

void hiros::k4abt::Converter::addSkeletons() {
  for (const auto& marker : marker_array_.markers) {
    skeleton_group_.addSkeleton(skeletons::types::Skeleton(
        getPersonId(marker), rclcpp::Time{marker.header.stamp}.seconds(),
        src_frame_, nMarkers(), nLinks()));
  }
}

void hiros::k4abt::Converter::addMarkers() {
  for (const auto& marker : marker_array_.markers) {
    auto skeleton_id{getPersonId(marker)};

    if (skeleton_group_.hasSkeleton(skeleton_id)) {
      auto confidence{getConfidence(marker)};

      if (std::isnan(confidence) || (!std::isnan(params_.min_confidence) &&
                                     confidence >= params_.min_confidence)) {
        auto joint_id{getJointId(marker)};
        auto joint_name{params_.joint_names.count(joint_id) > 0
                            ? params_.joint_names.at(joint_id)
                            : "j" + std::to_string(joint_id)};

        skeleton_group_.getSkeleton(skeleton_id)
            .addMarker(skeletons::types::Marker{
                joint_id,
                joint_name,
                confidence,
                {{skeletons::utils::toStruct(marker.pose.position),
                  skeletons::utils::toStruct(marker.pose.orientation)}}});
      }
    }
  }
}

void hiros::k4abt::Converter::addLinks() {
  for (auto& skeleton : skeleton_group_.skeletons) {
    for (const auto& link_prop : params_.link_properties) {
      // Do not include the links connecting missing joints
      if (skeleton.hasMarker(link_prop.parent_joint_id) &&
          skeleton.hasMarker(link_prop.child_joint_id)) {
        auto& parent_marker{skeleton.getMarker(link_prop.parent_joint_id)};
        auto& child_marker{skeleton.getMarker(link_prop.child_joint_id)};
        auto confidence{
            std::min(parent_marker.confidence, child_marker.confidence)};

        if (std::isnan(confidence) || (!std::isnan(params_.min_confidence) &&
                                       confidence >= params_.min_confidence)) {
          auto link_position{parent_marker.center.pose.position.lerp(
              child_marker.center.pose.position, 0.5)};
          auto link_orientation{
              link_prop.has_orientation
                  ? parent_marker.center.pose.orientation
                  : skeletons::types::Quaternion{
                        std::numeric_limits<double>::quiet_NaN(),
                        std::numeric_limits<double>::quiet_NaN(),
                        std::numeric_limits<double>::quiet_NaN(),
                        std::numeric_limits<double>::quiet_NaN()}};

          skeleton.addLink(skeletons::types::Link{
              link_prop.id, link_prop.name, link_prop.parent_joint_id,
              link_prop.child_joint_id, confidence,
              skeletons::types::KinematicState{
                  skeletons::types::Pose{link_position, link_orientation}}});
        }
      }
    }
  }
}

void hiros::k4abt::Converter::addBoundingBoxes() {
  for (auto& skeleton : skeleton_group_.skeletons) {
    skeleton.bounding_box = skeletons::utils::computeBoundingBox(skeleton);
  }
}

void hiros::k4abt::Converter::publishSkeletonGroup() {
  if (params_.publish_skeleton_group) {
    skel_group_pub_->publish(skeletons::utils::toMsg(skeleton_group_));
  }
}

void hiros::k4abt::Converter::publishTfs() {
  if (params_.publish_tfs) {
    for (const auto& skeleton : skeleton_group_.skeletons) {
      for (const auto& marker : skeleton.markers) {
        if (!skeletons::utils::isNaN(marker.center.pose)) {
          tf_broadcaster_->sendTransform(
              ks2tf(src_frame_ + "_" + std::to_string(skeleton.id) + "_m" +
                        std::to_string(marker.id),
                    marker.center));
        }
      }
      for (const auto& link : skeleton.links) {
        if (!skeletons::utils::isNaN(link.center.pose)) {
          tf_broadcaster_->sendTransform(
              ks2tf(src_frame_ + "_" + std::to_string(skeleton.id) + "_l" +
                        std::to_string(link.id),
                    link.center));
        }
      }
    }
  }
}

bool hiros::k4abt::Converter::empty(
    const visualization_msgs::msg::Marker& marker) const {
  return marker == visualization_msgs::msg::Marker();
}

int hiros::k4abt::Converter::getJointId(
    const visualization_msgs::msg::Marker& marker) const {
  return marker.id % 100;
}

int hiros::k4abt::Converter::getPersonId(
    const visualization_msgs::msg::Marker& marker) const {
  return (marker.id - getJointId(marker)) / 100;
}

double hiros::k4abt::Converter::getConfidence(
    const visualization_msgs::msg::Marker& marker) const {
  if (marker.text.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }

  // Reference: https://microsoft.github.io/Azure-Kinect-Body-Tracking/
  switch (marker.text.front()) {
    case '0':  // K4ABT_JOINT_CONFIDENCE_NONE
      return 0.125;
    case '1':  // K4ABT_JOINT_CONFIDENCE_LOW
      return 0.375;
    case '2':  // K4ABT_JOINT_CONFIDENCE_MEDIUM
      return 0.625;
    case '3':  // K4ABT_JOINT_CONFIDENCE_HIGH
      return 0.875;
    default:
      return std::numeric_limits<double>::quiet_NaN();
  }
}

visualization_msgs::msg::Marker hiros::k4abt::Converter::getMarker(
    const int& person_id, const int& sor_id) const {
  auto marker_id{100 * person_id + sor_id};

  for (const auto& marker : marker_array_.markers) {
    if (marker.id == marker_id) {
      return marker;
    }
  }

  return visualization_msgs::msg::Marker();
}

unsigned int hiros::k4abt::Converter::nMarkers() const {
  return static_cast<unsigned int>(params_.joint_names.size());
}

unsigned int hiros::k4abt::Converter::nLinks() const {
  return static_cast<unsigned int>(
      std::count_if(params_.link_properties.begin(),
                    params_.link_properties.end(), [&](const auto& e) {
                      return (e.parent_joint_id >= 0 && e.child_joint_id >= 0);
                    }));
}

geometry_msgs::msg::TransformStamped hiros::k4abt::Converter::ks2tf(
    const std::string& name,
    const hiros::skeletons::types::KinematicState& ks) const {
  geometry_msgs::msg::TransformStamped tf{};

  tf.header.frame_id = skeleton_group_.frame;
  tf.header.stamp = rclcpp::Time{static_cast<long>(skeleton_group_.time * 1e9)};
  tf.child_frame_id = name;
  tf.transform.translation =
      skeletons::utils::isNaN(ks.pose.position)
          ? geometry_msgs::msg::Vector3{}
          : skeletons::utils::toVector3Msg(ks.pose.position);
  tf.transform.rotation = skeletons::utils::isNaN(ks.pose.orientation)
                              ? geometry_msgs::msg::Quaternion{}
                              : skeletons::utils::toMsg(ks.pose.orientation);

  return tf;
}

void hiros::k4abt::Converter::callback(
    const visualization_msgs::msg::MarkerArray& msg) {
  if (!rclcpp::ok()) {
    stop();
    exit(EXIT_FAILURE);
  }

  if (!msg.markers.empty()) {
    marker_array_ = msg;
    if (configureGlobalFrameConverter()) {
      toGlobalReferenceFrame();
      fillSkeletonGroup();
      publishSkeletonGroup();
      publishTfs();
    }
  }
}
