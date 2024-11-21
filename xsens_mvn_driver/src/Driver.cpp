#include "xsens_mvn_driver/Driver.h"

#include <ctime>

const int k_hour2sec = 3600;
const int k_sec2msec = 1000;
const int k_msec2usec = 1e6;

xsens::mvn::Driver::Driver()
  : Node("xsens_mvn_driver")
  , segment_names_({{1, "Pelvis"},
                    {2, "L5"},
                    {3, "L3"},
                    {4, "T12"},
                    {5, "T8"},
                    {6, "Neck"},
                    {7, "Head"},
                    {8, "Right Shoulder"},
                    {9, "Right Upper Arm"},
                    {10, "Right Forearm"},
                    {11, "Right Hand"},
                    {12, "Left Shoulder"},
                    {13, "Left Upper Arm"},
                    {14, "Left Forearm"},
                    {15, "Left Hand"},
                    {16, "Right Upper Leg"},
                    {17, "Right Lower Leg"},
                    {18, "Right Foot"},
                    {19, "Right Toe"},
                    {20, "Left Upper Leg"},
                    {21, "Left Lower Leg"},
                    {22, "Left Foot"},
                    {23, "Left Toe"},
                    {24, "Right Carpus"},
                    {25, "Right First MC"},
                    {26, "Right First PP"},
                    {27, "Right First DP"},
                    {28, "Right Second MC"},
                    {29, "Right Second PP"},
                    {30, "Right Second MP"},
                    {31, "Right Second DP"},
                    {32, "Right Third MC"},
                    {33, "Right Third PP"},
                    {34, "Right Third MP"},
                    {35, "Right Third DP"},
                    {36, "Right Fourth MC"},
                    {37, "Right Fourth PP"},
                    {38, "Right Fourth MP"},
                    {39, "Right Fourth DP"},
                    {40, "Right Fifth MC"},
                    {41, "Right Fifth PP"},
                    {42, "Right Fifth MP"},
                    {43, "Right Fifth DP"},
                    {44, "Left Carpus"},
                    {45, "Left First MC"},
                    {46, "Left First PP"},
                    {47, "Left First DP"},
                    {48, "Left Second MC"},
                    {49, "Left Second PP"},
                    {50, "Left Second MP"},
                    {51, "Left Second DP"},
                    {52, "Left Third MC"},
                    {53, "Left Third PP"},
                    {54, "Left Third MP"},
                    {55, "Left Third DP"},
                    {56, "Left Fourth MC"},
                    {57, "Left Fourth PP"},
                    {58, "Left Fourth MP"},
                    {59, "Left Fourth DP"},
                    {60, "Left Fifth MC"},
                    {61, "Left Fifth PP"},
                    {62, "Left Fifth MP"},
                    {63, "Left Fifth DP"}})
  , joints_names_({{1, "jL5S1"},
                   {2, "jL4L3"},
                   {3, "jL1T12"},
                   {4, "jT9T8"},
                   {5, "jT1C7"},
                   {6, "jC1Head"},
                   {7, "jRightC7Shoulder"},
                   {8, "jRightShoulder"},
                   {9, "jRightElbow"},
                   {10, "jRightWrist"},
                   {11, "jLeftC7Shoulder"},
                   {12, "jLeftShoulder"},
                   {13, "jLeftElbow"},
                   {14, "jLeftWrist"},
                   {15, "jRightHip"},
                   {16, "jRightKnee"},
                   {17, "jRightAnkle"},
                   {18, "jRightBallFoot"},
                   {19, "jLeftHip"},
                   {20, "jLeftKnee"},
                   {21, "jLeftAnkle"},
                   {22, "jLeftBallFoot"},
                   {23, "jT8Head"},
                   {24, "jT8LeftUpperArm"},
                   {25, "jT8RightUpperArm"},
                   {26, "jPelvisT8"},
                   {27, "jVerticalPelvis"},
                   {28, "jVerticalT8"},
                   {29, "jRightFirstCMC"},
                   {30, "jRightFirstMCP"},
                   {31, "jRightIP"},
                   {32, "jRightSecondCMC"},
                   {33, "jRightSecondMCP"},
                   {34, "jRightSecondPIP"},
                   {35, "jRightSecondDIP"},
                   {36, "jRightThirdCMC"},
                   {37, "jRightThirdMCP"},
                   {38, "jRightThirdPIP"},
                   {39, "jRightThirdDIP"},
                   {40, "jRightFourthCMC"},
                   {41, "jRightFourthMCP"},
                   {42, "jRightFourthPIP"},
                   {43, "jRightFourthDIP"},
                   {44, "jRightFifthCMC"},
                   {45, "jRightFifthMCP"},
                   {46, "jRightFifthPIP"},
                   {47, "jRightFifthDIP"},
                   {48, "jLeftFirstCMC"},
                   {49, "jLeftFirstMCP"},
                   {50, "jLeftIP"},
                   {51, "jLeftSecondCMC"},
                   {52, "jLeftSecondMCP"},
                   {53, "jLeftSecondPIP"},
                   {54, "jLeftSecondDIP"},
                   {55, "jLeftThirdCMC"},
                   {56, "jLeftThirdMCP"},
                   {57, "jLeftThirdPIP"},
                   {58, "jLeftThirdDIP"},
                   {59, "jLeftFourthCMC"},
                   {60, "jLeftFourthMCP"},
                   {61, "jLeftFourthPIP"},
                   {62, "jLeftFourthDIP"},
                   {63, "jLeftFifthCMC"},
                   {64, "jLeftFifthMCP"},
                   {65, "jLeftFifthPIP"},
                   {66, "jLeftFifthDIP"}})
{
  nodeConfiguration();
  udpServer_.reset(new UdpServer(host_destination_, port_));
}

xsens::mvn::Driver::~Driver() {}

void xsens::mvn::Driver::nodeConfiguration()
{
  declare_parameter<int>("port", 9763);
  declare_parameter<std::string>("host_destination", "127.0.0.1");

  declare_parameter<std::string>("frame_id_string", "world");

  declare_parameter<bool>("publish_angular_segment_kinematics", true);
  declare_parameter<bool>("publish_center_of_mass", true);
  declare_parameter<bool>("publish_character_metadata", true);
  declare_parameter<bool>("publish_joint_angles", true);
  declare_parameter<bool>("publish_linear_segment_kinematics", true);
  declare_parameter<bool>("publish_tracker_kinematics", true);
  declare_parameter<bool>("publish_virtual_marker_set", true);

  declare_parameter<std::string>("topic_angular_segment_kinematics", "angular_segment_kinematics");
  declare_parameter<std::string>("topic_center_of_mass", "center_of_mass");
  declare_parameter<std::string>("topic_character_metadata", "character_metadata");
  declare_parameter<std::string>("topic_joint_angles", "joint_angles");
  declare_parameter<std::string>("topic_linear_segment_kinematics", "linear_segment_kinematics");
  declare_parameter<std::string>("topic_tracker_kinematics", "tracker_kinematics");
  declare_parameter<std::string>("topic_virtual_marker_set", "virtual_marker_set");

  get_parameter("port", port_);
  get_parameter("host_destination", host_destination_);

  get_parameter("frame_id_string", frame_id_string_);

  get_parameter("publish_angular_segment_kinematics", publish_angular_segment_kinematics_);
  get_parameter("publish_center_of_mass", publish_center_of_mass_);
  get_parameter("publish_character_metadata", publish_character_metadata_);
  get_parameter("publish_joint_angles", publish_joint_angles_);
  get_parameter("publish_linear_segment_kinematics", publish_linear_segment_kinematics_);
  get_parameter("publish_tracker_kinematics", publish_tracker_kinematics_);
  get_parameter("publish_virtual_marker_set", publish_virtual_marker_set_);

  get_parameter("topic_angular_segment_kinematics", topic_angular_segment_kinematics_);
  get_parameter("topic_center_of_mass", topic_center_of_mass_);
  get_parameter("topic_character_metadata", topic_character_metadata_);
  get_parameter("topic_joint_angles", topic_joint_angles_);
  get_parameter("topic_linear_segment_kinematics", topic_linear_segment_kinematics_);
  get_parameter("topic_tracker_kinematics", topic_tracker_kinematics_);
  get_parameter("topic_virtual_marker_set", topic_virtual_marker_set_);

  timer_ = create_wall_timer(std::chrono::milliseconds(1), std::bind(&Driver::timerCallback, this));

  RCLCPP_INFO_STREAM(get_logger(), "Node configuration successful.");
}

void xsens::mvn::Driver::timerCallback()
{
  datagram_ = udpServer_->readMessagesRos2();
  if (datagram_ != nullptr) {

    createHeader();

    switch (static_cast<xsens::mvn::StreamingProtocol>(datagram_->messageType())) {
      // case SPPoseEuler: //removed because it is not used and with poorly written APIs (EULER_COMMENT)
      // break;
      case xsens::mvn::SPPoseQuaternion:
        break;
      case xsens::mvn::SPPosePositions:
        publishVirtualMarkerSet();
        break;
      case xsens::mvn::SPMetaScaling:
        break;
      case xsens::mvn::SPMetaMoreMeta:
        publishCharacterMetadata();
        break;
      case xsens::mvn::SPJointAngles:
        publishJointAngles();
        break;
      case xsens::mvn::SPLinearSegmentKinematics:
        publishLinearSegmentKinematics();
        break;
      case xsens::mvn::SPAngularSegmentKinematics:
        publishAngularSegmentKinematics();
        break;
      case xsens::mvn::SPTrackerKinematics:
        publishTrackerKinematics();
        break;
      case xsens::mvn::SPCenterOfMass:
        publishCenterOfMass();
        break;
      case xsens::mvn::SPTimeCode:
        break;

      default:
        break;
    }
  }
}

time_t xsens::mvn::Driver::getCurrentDay() const
{
  time_t raw_time;
  struct tm* time_info;
  time(&raw_time);
  time_info = localtime(&raw_time);
  time_info->tm_hour = static_cast<int>(time_info->tm_gmtoff) / k_hour2sec;
  time_info->tm_min = 0;
  time_info->tm_sec = 0;

  return mktime(time_info);
}

builtin_interfaces::msg::Time xsens::mvn::Driver::getStamp() const
{
  builtin_interfaces::msg::Time stamp;

  stamp.sec = static_cast<int>(getCurrentDay()) + datagram_->frameTime() / k_sec2msec;
  stamp.nanosec = static_cast<unsigned int>((datagram_->frameTime() - stamp.sec * k_sec2msec) * k_msec2usec);

  return stamp;
}

void xsens::mvn::Driver::createHeader()
{
  header_.frame_id = frame_id_string_;
  auto stamp = getStamp();
  if (rclcpp::Time(stamp) > rclcpp::Time(header_.stamp)) { // Required to have correct stamp also in character metadata,
                                                           // which does not include frame time information
    header_.stamp = stamp;
  }
}

void xsens::mvn::Driver::publishAngularSegmentKinematics()
{
  if (publish_angular_segment_kinematics_) {
    auto message = xsens_mvn_driver::msg::AngularSegmentKinematics();
    auto message_element = xsens_mvn_driver::msg::AngularSegment();

    for (const auto& ang_seg :
         std::dynamic_pointer_cast<xsens::mvn::AngularSegmentKinematicsDatagram>(datagram_)->getData()) {
      message_element.id = ang_seg.segment_id;
      message_element.name = segment_names_.count(ang_seg.segment_id) > 0
                               ? segment_names_.at(ang_seg.segment_id)
                               : "segment_" + std::to_string(ang_seg.segment_id);

      message_element.orientation.w = static_cast<double>(ang_seg.segment_orien.at(0));
      message_element.orientation.x = static_cast<double>(ang_seg.segment_orien.at(1));
      message_element.orientation.y = static_cast<double>(ang_seg.segment_orien.at(2));
      message_element.orientation.z = static_cast<double>(ang_seg.segment_orien.at(3));
      message_element.velocity.x = static_cast<double>(ang_seg.angular_veloc.at(0));
      message_element.velocity.y = static_cast<double>(ang_seg.angular_veloc.at(1));
      message_element.velocity.z = static_cast<double>(ang_seg.angular_veloc.at(2));
      message_element.acceleration.x = static_cast<double>(ang_seg.angular_accel.at(0));
      message_element.acceleration.y = static_cast<double>(ang_seg.angular_accel.at(1));
      message_element.acceleration.z = static_cast<double>(ang_seg.angular_accel.at(2));

      message.segments.push_back(message_element);
    }
    message.header = header_;

    auto id = datagram_->avatarId();

    if (publishers_angular_segment_kinematics_.count(id) == 0) {
      publishers_angular_segment_kinematics_.emplace(
        id,
        create_publisher<xsens_mvn_driver::msg::AngularSegmentKinematics>(
          "suit" + std::to_string(id) + "/" + topic_angular_segment_kinematics_, 10));
    }
    publishers_angular_segment_kinematics_.at(id)->publish(message);
  }
}

void xsens::mvn::Driver::publishCenterOfMass()
{
  if (publish_center_of_mass_) {
    xsens::mvn::CenterOfMass data = std::dynamic_pointer_cast<xsens::mvn::CenterOfMassDatagram>(datagram_)->getData();
    auto message = xsens_mvn_driver::msg::CenterOfMass();
    message.position.x = static_cast<double>(data.pos.at(0));
    message.position.y = static_cast<double>(data.pos.at(1));
    message.position.z = static_cast<double>(data.pos.at(2));
    message.velocity.x = static_cast<double>(data.vel.at(0));
    message.velocity.y = static_cast<double>(data.vel.at(1));
    message.velocity.z = static_cast<double>(data.vel.at(2));
    message.acceleration.x = static_cast<double>(data.vel.at(0));
    message.acceleration.y = static_cast<double>(data.vel.at(1));
    message.acceleration.z = static_cast<double>(data.vel.at(2));

    message.header = header_;

    auto id = datagram_->avatarId();

    if (publishers_center_of_mass_.count(id) == 0) {
      publishers_center_of_mass_.emplace(id,
                                         create_publisher<xsens_mvn_driver::msg::CenterOfMass>(
                                           "suit" + std::to_string(id) + "/" + topic_center_of_mass_, 10));
    }
    publishers_center_of_mass_.at(id)->publish(message);
  }
}

void xsens::mvn::Driver::publishCharacterMetadata()
{
  if (publish_character_metadata_) {
    xsens::mvn::CharacterMetadata data = std::dynamic_pointer_cast<xsens::mvn::MetaDatagram>(datagram_)->getData();
    auto message = xsens_mvn_driver::msg::CharacterMetadata();

    if (data.items.size()) {
      if (data.items.count("name") > 0) {
        message.suit_name = data.items.at("name");
      }
      else {
        message.suit_name = "";
      }

      if (data.items.count("color") > 0) {
        int32_t hexValue = std::stoi(data.items.at("color"), nullptr, 16);
        message.suit_color.r = static_cast<float>(((hexValue >> 16) & 0xFF) / 255.0);
        message.suit_color.g = static_cast<float>(((hexValue >> 8) & 0xFF) / 255.0);
        message.suit_color.b = static_cast<float>(((hexValue) &0xFF) / 255.0);
        message.suit_color.a = 1;
      }
      else {
        message.suit_color.r = message.suit_color.g = message.suit_color.b = message.suit_color.a =
          std::numeric_limits<float>::quiet_NaN();
      }

      if (data.items.count("xmid") > 0) {
        message.device_id = std::stoi(data.items.at("xmid"), nullptr, 16);
      }
      else {
        message.device_id = -1;
      }
    }
    message.avatar_id = datagram_->avatarId();

    message.header = header_;

    auto id = datagram_->avatarId();

    if (publishers_character_metadata_.count(id) == 0) {
      publishers_character_metadata_.emplace(id,
                                             create_publisher<xsens_mvn_driver::msg::CharacterMetadata>(
                                               "suit" + std::to_string(id) + "/" + topic_character_metadata_, 10));
    }
    publishers_character_metadata_.at(id)->publish(message);
  }
}

void xsens::mvn::Driver::publishJointAngles()
{
  if (publish_joint_angles_) {
    auto message = xsens_mvn_driver::msg::JointAngles();
    auto message_element = xsens_mvn_driver::msg::JointAngle();

    std::size_t idx = 0; // TODO
    for (const auto& joint : std::dynamic_pointer_cast<xsens::mvn::JointAnglesDatagram>(datagram_)->getData()) {
      message_element.name = joints_names_.count(++idx) > 0 ? joints_names_.at(idx) : "joint_" + std::to_string(idx);
      message_element.abd = static_cast<double>(joint.rotation.at(0));
      message_element.ier = static_cast<double>(joint.rotation.at(1));
      message_element.fe = static_cast<double>(joint.rotation.at(2));

      message.joint_angles.push_back(message_element);
    }
    message.header = header_;

    auto id = datagram_->avatarId();

    if (publishers_joint_angles_.count(id) == 0) {
      publishers_joint_angles_.emplace(id,
                                       create_publisher<xsens_mvn_driver::msg::JointAngles>(
                                         "suit" + std::to_string(id) + "/" + topic_joint_angles_, 10));
    }
    publishers_joint_angles_.at(id)->publish(message);
  }
}

void xsens::mvn::Driver::publishLinearSegmentKinematics()
{
  if (publish_linear_segment_kinematics_) {
    auto message = xsens_mvn_driver::msg::LinearSegmentKinematics();
    auto message_element = xsens_mvn_driver::msg::LinearSegment();

    for (const auto& lin_seg :
         std::dynamic_pointer_cast<xsens::mvn::LinearSegmentKinematicsDatagram>(datagram_)->getData()) {
      message_element.id = lin_seg.segment_id;
      message_element.name = segment_names_.count(lin_seg.segment_id) > 0
                               ? segment_names_.at(lin_seg.segment_id)
                               : "segment_" + std::to_string(lin_seg.segment_id);

      message_element.position.x = static_cast<double>(lin_seg.pos.at(0));
      message_element.position.y = static_cast<double>(lin_seg.pos.at(1));
      message_element.position.z = static_cast<double>(lin_seg.pos.at(2));
      message_element.velocity.x = static_cast<double>(lin_seg.velocity.at(0));
      message_element.velocity.y = static_cast<double>(lin_seg.velocity.at(1));
      message_element.velocity.z = static_cast<double>(lin_seg.velocity.at(2));
      message_element.acceleration.x = static_cast<double>(lin_seg.acceleration.at(0));
      message_element.acceleration.y = static_cast<double>(lin_seg.acceleration.at(1));
      message_element.acceleration.z = static_cast<double>(lin_seg.acceleration.at(2));

      message.segments.push_back(message_element);
    }
    message.header = header_;

    auto id = datagram_->avatarId();

    if (publishers_linear_segment_kinematics_.count(id) == 0) {
      publishers_linear_segment_kinematics_.emplace(
        id,
        create_publisher<xsens_mvn_driver::msg::LinearSegmentKinematics>(
          "suit" + std::to_string(id) + "/" + topic_linear_segment_kinematics_, 10));
    }
    publishers_linear_segment_kinematics_.at(id)->publish(message);
  }
}

void xsens::mvn::Driver::publishTrackerKinematics()
{
  if (publish_tracker_kinematics_) {
    auto message = xsens_mvn_driver::msg::TrackerKinematics();
    auto message_element = xsens_mvn_driver::msg::Tracker();

    for (const auto& traker : std::dynamic_pointer_cast<xsens::mvn::TrackerKinematicsDatagram>(datagram_)->getData()) {
      message_element.segment_id = traker.segmentId;
      message_element.segment_name = segment_names_.count(traker.segmentId) > 0
                                       ? segment_names_.at(traker.segmentId)
                                       : "segment_" + std::to_string(traker.segmentId);

      message_element.imu.orientation.w = static_cast<double>(traker.sens_rot.at(0));
      message_element.imu.orientation.x = static_cast<double>(traker.sens_rot.at(1));
      message_element.imu.orientation.y = static_cast<double>(traker.sens_rot.at(2));
      message_element.imu.orientation.z = static_cast<double>(traker.sens_rot.at(3));
      message_element.imu.angular_velocity.x = static_cast<double>(traker.sen_gyr.at(0));
      message_element.imu.angular_velocity.y = static_cast<double>(traker.sen_gyr.at(1));
      message_element.imu.angular_velocity.z = static_cast<double>(traker.sen_gyr.at(2));
      message_element.imu.linear_acceleration.x = static_cast<double>(traker.sen_acc.at(0));
      message_element.imu.linear_acceleration.y = static_cast<double>(traker.sen_acc.at(1));
      message_element.imu.linear_acceleration.z = static_cast<double>(traker.sen_acc.at(2));
      message_element.mag.magnetic_field.x = static_cast<double>(traker.sen_mag.at(0));
      message_element.mag.magnetic_field.y = static_cast<double>(traker.sen_mag.at(1));
      message_element.mag.magnetic_field.z = static_cast<double>(traker.sen_mag.at(2));

      message.trackers.push_back(message_element);
    }
    message.header = header_;

    auto id = datagram_->avatarId();

    if (publishers_tracker_kinematics_.count(id) == 0) {
      publishers_tracker_kinematics_.emplace(id,
                                             create_publisher<xsens_mvn_driver::msg::TrackerKinematics>(
                                               "suit" + std::to_string(id) + "/" + topic_tracker_kinematics_, 10));
    }
    publishers_tracker_kinematics_.at(id)->publish(message);
  }
}

void xsens::mvn::Driver::publishVirtualMarkerSet()
{
  if (publish_virtual_marker_set_) {
    auto message = xsens_mvn_driver::msg::VirtualMarkerSet();
    auto message_element = xsens_mvn_driver::msg::VirtualMarker();

    for (const auto& marker : std::dynamic_pointer_cast<xsens::mvn::PositionDatagram>(datagram_)->getData()) {
      message_element.virtual_marker_id = marker.virtual_marker_id;
      message_element.segment_id = marker.virtual_marker_id / 256;
      message_element.segment_name = "segment_" + std::to_string(message_element.segment_id); 
      //message_element.segment_name = segment_names_.at(static_cast<std::size_t>(message_element.segment_id));
      message_element.point_id = marker.virtual_marker_id % 256;
      message_element.position.x = static_cast<double>(marker.point_pos.at(0));
      message_element.position.y = static_cast<double>(marker.point_pos.at(1));
      message_element.position.z = static_cast<double>(marker.point_pos.at(2));

      message.virtual_markers.push_back(message_element);
    }
    message.header = header_;

    auto id = datagram_->avatarId();

    if (publishers_virtual_marker_set_.count(id) == 0) {
      publishers_virtual_marker_set_.emplace(id,
                                             create_publisher<xsens_mvn_driver::msg::VirtualMarkerSet>(
                                               "suit" + std::to_string(id) + "/" + topic_virtual_marker_set_, 10));
    }
    publishers_virtual_marker_set_.at(id)->publish(message);
  }
}
