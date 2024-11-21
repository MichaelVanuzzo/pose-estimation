#ifndef xsens_mvn_driver_Driver_h
#define xsens_mvn_driver_Driver_h

#include <chrono>
#include <string>
#include <vector>

#include "xsens_mvn_driver/Datagram.h"
#include "xsens_mvn_driver/DatagramHeaders.h"
#include "xsens_mvn_driver/DatagramStructures.h"
#include "xsens_mvn_driver/UdpServer.h"

// ROS2
#include "rclcpp/rclcpp.hpp"
#include "xsens_mvn_driver/Ros2MessageHeaders.h"

namespace xsens {
  namespace mvn {

    class Driver : public rclcpp::Node
    {
    public:
      Driver();
      ~Driver();

    private:
      void nodeConfiguration();
      void timerCallback();

      time_t getCurrentDay() const;
      builtin_interfaces::msg::Time getStamp() const;
      void createHeader();

      void publishAngularSegmentKinematics();
      void publishCenterOfMass();
      void publishCharacterMetadata();
      void publishJointAngles();
      void publishLinearSegmentKinematics();
      void publishTrackerKinematics();
      void publishVirtualMarkerSet();

      const std::map<int, std::string> segment_names_;
      const std::map<int, std::string> joints_names_;

      std::shared_ptr<Datagram> datagram_;
      std_msgs::msg::Header header_;

      rclcpp::TimerBase::SharedPtr timer_;
      std::unique_ptr<UdpServer> udpServer_;

      uint16_t port_;
      std::string host_destination_;

      std::string frame_id_string_;

      // CHECK ACTIVE PUBLISHER
      bool publish_angular_segment_kinematics_;
      bool publish_center_of_mass_;
      bool publish_character_metadata_;
      bool publish_joint_angles_;
      bool publish_linear_segment_kinematics_;
      bool publish_tracker_kinematics_;
      bool publish_virtual_marker_set_;

      // TOPIC NAMES
      std::string topic_angular_segment_kinematics_;
      std::string topic_center_of_mass_;
      std::string topic_character_metadata_;
      std::string topic_joint_angles_;
      std::string topic_linear_segment_kinematics_;
      std::string topic_tracker_kinematics_;
      std::string topic_virtual_marker_set_;

      // PUBLISHERS
      std::map<uint8_t, rclcpp::Publisher<xsens_mvn_driver::msg::AngularSegmentKinematics>::SharedPtr>
        publishers_angular_segment_kinematics_;
      std::map<uint8_t, rclcpp::Publisher<xsens_mvn_driver::msg::CenterOfMass>::SharedPtr> publishers_center_of_mass_;
      std::map<uint8_t, rclcpp::Publisher<xsens_mvn_driver::msg::CharacterMetadata>::SharedPtr>
        publishers_character_metadata_;
      std::map<uint8_t, rclcpp::Publisher<xsens_mvn_driver::msg::JointAngles>::SharedPtr> publishers_joint_angles_;
      std::map<uint8_t, rclcpp::Publisher<xsens_mvn_driver::msg::LinearSegmentKinematics>::SharedPtr>
        publishers_linear_segment_kinematics_;
      std::map<uint8_t, rclcpp::Publisher<xsens_mvn_driver::msg::TrackerKinematics>::SharedPtr>
        publishers_tracker_kinematics_;
      std::map<uint8_t, rclcpp::Publisher<xsens_mvn_driver::msg::VirtualMarkerSet>::SharedPtr>
        publishers_virtual_marker_set_;
    };

  } // namespace mvn
} // namespace xsens

#endif
