#ifndef xsens_mvn_driver_DatagramStructures_h
#define xsens_mvn_driver_DatagramStructures_h

#include <map>
#include <string>
#include <vector>

namespace xsens {
  namespace mvn {

    struct Header
    {
      int seconds;
      int nanoseconds;
      std::string frame_id;
    };

    struct AngularSegment
    {
      int segment_id;
      std::vector<float> segment_orien;
      std::vector<float> angular_veloc;
      std::vector<float> angular_accel;

      AngularSegment()
        : segment_orien(4)
        , angular_veloc(3)
        , angular_accel(3)
      {}
    };

    struct CenterOfMass
    {
      std::vector<float> pos;
      std::vector<float> vel;
      std::vector<float> acc;

      CenterOfMass()
        : pos(3)
        , vel(3)
        , acc(3)
      {}
    };

    struct Euler
    {
      int segment_id;
      std::vector<float> pos;
      std::vector<float> rotation;

      Euler()
        : pos(3)
        , rotation(3)
      {}
    };

    struct JointAngle
    {
      int parent;
      int child;
      std::vector<float> rotation;

      JointAngle()
        : rotation(3)
      {}
    };

    struct LinearSegment
    {
      int segment_id;
      std::vector<float> pos;
      std::vector<float> velocity;
      std::vector<float> acceleration;

      LinearSegment()
        : pos(3)
        , velocity(3)
        , acceleration(3)
      {}
    };

    struct CharacterMetadata
    {
      std::map<std::string, std::string> items; //"name", "color", "xmid"
    };

    struct VirtualMarker
    {
      int virtual_marker_id;
      std::vector<float> point_pos;

      VirtualMarker()
        : point_pos(3)
      {}
    };

    struct Quaternion
    {
      int segment_id;
      std::vector<float> position;
      std::vector<float> orientation;

      Quaternion()
        : position(3)
        , orientation(4)
      {}
    };

    struct ScalePointDefinition
    {
      int16_t segment_id;
      int16_t point_id;
      std::string segment_name;
      int32_t characteristic_of_point;
      std::vector<float> pos;

      ScalePointDefinition()
        : pos(3)
      {}
    };

    struct ScaleNullPoseDefinition
    {
      std::string segment_name;
      std::vector<float> pos;

      ScaleNullPoseDefinition()
        : pos(3)
      {}
    };

    struct TimeCode
    {
      long int nano;
      int hour;
      int minute;
      int second;
    };

    struct Tracker
    {
      int segmentId;
      std::vector<float> sens_rot;
      std::vector<float> sen_freeAcc;
      std::vector<float> sen_acc;
      std::vector<float> sen_gyr;
      std::vector<float> sen_mag;

      Tracker()
        : sens_rot(4)
        , sen_freeAcc(3)
        , sen_acc(3)
        , sen_gyr(3)
        , sen_mag(3)
      {}
    };

  } // namespace mvn
} // namespace xsens

#endif
