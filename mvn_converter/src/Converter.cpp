// ROS dependencies
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// Custom external packages dependencies
#include "skeletons/utils.h"

// Internal dependencies
#include "mvn_converter/Converter.h"

const double k_eps{0.001};

hiros::mvn::Converter::Converter() : Node("hiros_mvn_converter") { start(); }

hiros::mvn::Converter::~Converter() { stop(); }

void hiros::mvn::Converter::start() {
  configure();

  RCLCPP_INFO_STREAM(get_logger(),
                     BASH_MSG_GREEN << "Running" << BASH_MSG_RESET);
}

void hiros::mvn::Converter::stop() const {
  RCLCPP_INFO_STREAM(get_logger(),
                     BASH_MSG_GREEN << "Stopped" << BASH_MSG_RESET);

  rclcpp::shutdown();
}

void hiros::mvn::Converter::configure() {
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

void hiros::mvn::Converter::getParams() {
  getParam("input_linear_segment_kinematics_topic",
           params_.input_linear_segment_kinematics_topic);
  getParam("input_tracker_kinematics_topic",
           params_.input_tracker_kinematics_topic);
  getParam("output_topic", params_.output_topic);

  getParam("use_linear_segment_kinematics",
           params_.use_linear_segment_kinematics);
  getParam("use_tracker_kinematics", params_.use_tracker_kinematics);
  getParam("publish_skeleton", params_.publish_skeleton);
  getParam("publish_tfs", params_.publish_tfs);

  getParam("publish_in_global_reference_frame",
           params_.publish_in_global_reference_frame);
  getParam("global_reference_frame", params_.global_reference_frame);

  getParam("override_skeleton_frame", params_.override_skeleton_frame);
  getParam("new_frame", params_.new_frame);

  getParam("skeleton_id", params_.skeleton_id);

  parseJointsConfig();
  parseLinksConfig();
}

void hiros::mvn::Converter::parseJointsConfig() {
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

void hiros::mvn::Converter::parseLinksConfig() {
  std::vector<std::string> links{};
  getParam("links", links);

  int id{};
  std::string name{};
  int parent_joint_id{};
  int child_joint_id{};
  bool has_orientation{};
  for (const auto& link : links) {
    getParam(link + ".id", id);
    getParam(link + ".name", name);
    getParam(link + ".parent_joint_id", parent_joint_id);
    getParam(link + ".child_joint_id", child_joint_id);
    getParam(link + ".has_orientation", has_orientation);
    params_.link_properties.push_back(
        {id, name, parent_joint_id, child_joint_id, has_orientation});
  }
}

void hiros::mvn::Converter::setupRosTopics() {
  if (params_.use_linear_segment_kinematics) {
    linear_segment_kinematics_sub_ =
        create_subscription<xsens_mvn_driver::msg::LinearSegmentKinematics>(
            params_.input_linear_segment_kinematics_topic, 10,
            std::bind(&Converter::linearSegmentKinematicsCallback, this,
                      std::placeholders::_1));
  }

  if (params_.use_tracker_kinematics) {
    tracker_kinematics_sub_ =
        create_subscription<xsens_mvn_driver::msg::TrackerKinematics>(
            params_.input_tracker_kinematics_topic, 10,
            std::bind(&Converter::trackerKinematicsCallback, this,
                      std::placeholders::_1));
  }

  if (params_.publish_skeleton) {
    stamped_skeleton_pub_ =
        create_publisher<hiros_skeleton_msgs::msg::StampedSkeleton>(
            params_.output_topic, 10);
  }
}

bool hiros::mvn::Converter::configureGlobalFrameConverter() {
  if (!tf_configured_) {
    if (params_.publish_in_global_reference_frame) {
      if (!tf_buffer_->_frameExists(skeleton_.frame)) {
        RCLCPP_FATAL_STREAM(get_logger(), "Cannot find tf between <"
                                              << skeleton_.frame << "> and <"
                                              << params_.global_reference_frame
                                              << ">. Unable to continue");
        stop();
      }
    }

    tf_configured_ = true;
  }

  return tf_configured_;
}

void hiros::mvn::Converter::toGlobalReferenceFrame() {
  if (params_.publish_in_global_reference_frame && tf_configured_) {
    for (auto& marker : skeleton_.markers) {
      toGlobalReferenceFrame(marker.center);
    }

    for (auto& link : skeleton_.links) {
      toGlobalReferenceFrame(link.center);
    }

    skeleton_.frame = params_.global_reference_frame;
  }
}

void hiros::mvn::Converter::toGlobalReferenceFrame(
    hiros::skeletons::types::KinematicState& ks) const {
  toGlobalReferenceFrame(ks.pose);
  toGlobalReferenceFrame(ks.velocity.linear);
  toGlobalReferenceFrame(ks.velocity.angular);
  toGlobalReferenceFrame(ks.acceleration.linear);
  toGlobalReferenceFrame(ks.acceleration.angular);
}

bool hiros::mvn::Converter::toGlobalReferenceFrame(
    hiros::skeletons::types::Pose& pose) const {
  if (!tf_buffer_->canTransform(params_.global_reference_frame, skeleton_.frame,
                                tf2::TimePointZero)) {
    return false;
  }

  geometry_msgs::msg::PoseStamped ps{};
  ps.header.frame_id = skeleton_.frame;
  ps.pose = skeletons::utils::toMsg(pose);

  pose = skeletons::utils::toStruct(
      tf_buffer_->transform(ps, params_.global_reference_frame).pose);
  return true;
}

bool hiros::mvn::Converter::toGlobalReferenceFrame(
    hiros::skeletons::types::Vector3& vec) const {
  skeletons::types::Pose pose{vec, {0., 0., 0., 1.}};
  return toGlobalReferenceFrame(pose);
}

void hiros::mvn::Converter::fillSkeleton() {
  skeleton_.time = now().seconds();

  skeleton_.id = params_.skeleton_id;
  skeleton_.src_time =
      params_.use_linear_segment_kinematics
          ? rclcpp::Time{linear_segment_kinematics_.header.stamp}.seconds()
          : rclcpp::Time{tracker_kinematics_.header.stamp}.seconds();
  skeleton_.src_frame = params_.use_linear_segment_kinematics
                            ? linear_segment_kinematics_.header.frame_id
                            : tracker_kinematics_.header.frame_id;

  skeleton_.frame =
      params_.override_skeleton_frame ? params_.new_frame : skeleton_.src_frame;

  addMarkers();
  addLinks();
  addBoundingBoxes();
}

void hiros::mvn::Converter::addMarkers() {
  if (!params_.use_linear_segment_kinematics) {
    return;
  }

  for (const auto& segment : linear_segment_kinematics_.segments) {
    auto joint_name{params_.joint_names.count(segment.id) > 0
                        ? params_.joint_names.at(segment.id)
                        : segment.name};

    skeleton_.updMarker(skeletons::types::Marker(
        static_cast<int>(segment.id), joint_name, 1.,
        {skeletons::utils::toStruct(segment.position),
         skeletons::utils::toStruct(segment.velocity),
         skeletons::utils::toStruct(segment.acceleration)}));
  }

  skeleton_.max_markers = nMarkers();
}

void hiros::mvn::Converter::addLinks() {
  if (params_.use_linear_segment_kinematics &&
      !linear_segment_kinematics_.segments.empty()) {
    for (const auto& link_prop : params_.link_properties) {
      skeletons::types::KinematicState link_ks{};

      if (skeleton_.hasMarker(link_prop.parent_joint_id)) {
        const auto& parent_marker{
            skeleton_.getMarker(link_prop.parent_joint_id)};

        link_ks = parent_marker.center;

        if (!link_prop.has_orientation) {
          link_ks.pose.orientation = {std::numeric_limits<double>::quiet_NaN(),
                                      std::numeric_limits<double>::quiet_NaN(),
                                      std::numeric_limits<double>::quiet_NaN(),
                                      std::numeric_limits<double>::quiet_NaN()};
        }

        if (skeleton_.hasMarker(link_prop.child_joint_id)) {
          const auto& child_marker{
              skeleton_.getMarker(link_prop.child_joint_id)};

          link_ks.pose.position = parent_marker.center.pose.position.lerp(
              child_marker.center.pose.position, 0.5);
        } else {
          link_ks.pose.position = {std::numeric_limits<double>::quiet_NaN(),
                                   std::numeric_limits<double>::quiet_NaN(),
                                   std::numeric_limits<double>::quiet_NaN()};
        }
      }

      skeleton_.updLink({link_prop.id, link_prop.name,
                         link_prop.parent_joint_id, link_prop.child_joint_id,
                         1., link_ks});
    }
  }

  if (params_.use_tracker_kinematics && !tracker_kinematics_.trackers.empty()) {
    for (const auto& tracker : tracker_kinematics_.trackers) {
      skeleton_.updLink(skeletons::types::Link{
          static_cast<int>(tracker.segment_id +
                           100),  // TODO: think about what to do for the ID
          tracker.segment_name,
          -1,
          -1,
          1.,
          {skeletons::types::Pose{
               skeletons::utils::toStruct(tracker.imu.orientation)},
           skeletons::types::Velocity{
               skeletons::utils::toStruct(tracker.imu.angular_velocity)}}});
    }
  }

  skeleton_.max_links = nLinks();
}

void hiros::mvn::Converter::addBoundingBoxes() {
  skeleton_.bounding_box = skeletons::utils::computeBoundingBox(skeleton_);
}

void hiros::mvn::Converter::publish() {
  if (okToPublish()) {
    toGlobalReferenceFrame();
    publishSkeleton();
    publishTfs();
  }

  latest_skeleton_time_ = skeleton_.time;
}

bool hiros::mvn::Converter::okToPublish() const {
  return (!params_.use_linear_segment_kinematics ||
          !params_.use_tracker_kinematics ||
          (skeleton_.time - latest_skeleton_time_) > k_eps);
}

void hiros::mvn::Converter::publishSkeleton() {
  if (params_.publish_skeleton) {
    stamped_skeleton_pub_->publish(skeletons::utils::toStampedMsg(skeleton_));
  }
}

void hiros::mvn::Converter::publishTfs() {
  if (params_.publish_tfs) {
    for (const auto& marker : skeleton_.markers) {
      if (!skeletons::utils::isNaN(marker.center.pose)) {
        tf_broadcaster_->sendTransform(
            ks2tf(skeleton_.frame + "_" + std::to_string(skeleton_.id) + "_m" +
                      std::to_string(marker.id),
                  marker.center));
      }
    }
    for (const auto& link : skeleton_.links) {
      if (!skeletons::utils::isNaN(link.center.pose)) {
        tf_broadcaster_->sendTransform(ks2tf(skeleton_.frame + "_" +
                                                 std::to_string(skeleton_.id) +
                                                 "_l" + std::to_string(link.id),
                                             link.center));
      }
    }
  }
}

unsigned int hiros::mvn::Converter::nMarkers() const {
  return static_cast<unsigned int>(params_.joint_names.size());
}

unsigned int hiros::mvn::Converter::nLinks() const {
  // TODO: test
  auto link_prop_cnt{
      std::count_if(params_.link_properties.begin(),
                    params_.link_properties.end(), [&](const auto& e) {
                      return (e.parent_joint_id >= 0 && e.child_joint_id >= 0);
                    })};

  // TODO: test
  auto extra_link_cnt = std::count_if(
      skeleton_.links.begin(), skeleton_.links.end(), [&](const auto& link) {
        return (std::find_if(params_.link_properties.begin(),
                             params_.link_properties.end(),
                             [&](const auto& link_prop) {
                               return link_prop.id == link.id;
                             }) != params_.link_properties.end());
      });

  return static_cast<unsigned int>(link_prop_cnt + extra_link_cnt);
}

geometry_msgs::msg::TransformStamped hiros::mvn::Converter::ks2tf(
    const std::string& t_name,
    const hiros::skeletons::types::KinematicState& t_ks) const {
  geometry_msgs::msg::TransformStamped tf;

  tf.header.frame_id = skeleton_.frame;
  tf.header.stamp = rclcpp::Time{static_cast<long>(skeleton_.time * 1e9)};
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

void hiros::mvn::Converter::linearSegmentKinematicsCallback(
    const xsens_mvn_driver::msg::LinearSegmentKinematics& msg) {
  if (!rclcpp::ok()) {
    stop();
    exit(EXIT_FAILURE);
  }

  if (!msg.segments.empty()) {
    linear_segment_kinematics_ = msg;

    fillSkeleton();
    linear_segment_kinematics_.segments.clear();

    if (configureGlobalFrameConverter()) {
      publish();
    }
  }
}

void hiros::mvn::Converter::trackerKinematicsCallback(
    const xsens_mvn_driver::msg::TrackerKinematics& msg) {
  if (!rclcpp::ok()) {
    stop();
    exit(EXIT_FAILURE);
  }

  if (!msg.trackers.empty()) {
    tracker_kinematics_ = msg;

    fillSkeleton();
    tracker_kinematics_.trackers.clear();

    if (configureGlobalFrameConverter()) {
      publish();
    }
  }
}
