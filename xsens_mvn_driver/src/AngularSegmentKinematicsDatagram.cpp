/*! \file
  \section FileCopyright Copyright Notice
  This is free and unencumbered software released into the public domain.

  Anyone is free to copy, modify, publish, use, compile, sell, or
  distribute this software, either in source code form or as a compiled
  binary, for any purpose, commercial or non-commercial, and by any
  means.

  In jurisdictions that recognize copyright laws, the author or authors
  of this software dedicate any and all copyright interest in the
  software to the public domain. We make this dedication for the benefit
  of the public at large and to the detriment of our heirs and
  successors. We intend this dedication to be an overt act of
  relinquishment in perpetuity of all present and future rights to this
  software under copyright law.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
  EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
  MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY CLAIM, DAMAGES OR
  OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
  ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
  OTHER DEALINGS IN THE SOFTWARE.
*/

#include "xsens_mvn_driver/AngularSegmentKinematicsDatagram.h"
#include <xstypes/xsmath.h>

/*! \class AngularSegmentKinematicsDatagram
  \brief a Angular Kinematics datagram (type 0x22)

  Information about each segment is sent as follows.

  4 bytes segment ID, in the range 1-30
  4 bytes q1 segment orientation quaternion component 1 (re)
  4 bytes q2 segment orientation quaternion component 1 (i)
  4 bytes q3 segment orientation quaternion component 1 (j)
  4 bytes q4 segment orientation quaternion component 1 (k)
  4 bytes angular velocity around segment x axis
  4 bytes angular velocity around segment y axis
  4 bytes angular velocity around segment z axis
  4 bytes angular acceleration around segment x axis
  4 bytes angular acceleration around segment y axis
  4 bytes angular acceleration around segment z axis

  Total: 44 bytes per segment

  The coordinates use a Z-Up, right-handed coordinate system.
*/

/*! Constructor */
xsens::mvn::AngularSegmentKinematicsDatagram::AngularSegmentKinematicsDatagram()
  : xsens::mvn::Datagram()
{
  setType(xsens::mvn::SPAngularSegmentKinematics);
}

/*! Destructor */
xsens::mvn::AngularSegmentKinematicsDatagram::~AngularSegmentKinematicsDatagram() {}

/*! Deserialize the data from \a arr
  \sa serializeData
*/
void xsens::mvn::AngularSegmentKinematicsDatagram::deserializeData(xsens::mvn::Streamer& inputStreamer)
{
  xsens::mvn::Streamer* streamer = &inputStreamer;

  for (int i = 0; i < dataCount(); ++i) {
    xsens::mvn::AngularSegment ang_seg;

    // Store the segement Id -> 4 byte
    streamer->read(ang_seg.segment_id);

    // Store the Segment orientation in a Vector -> 16 byte	(4 x 4 byte)
    for (std::size_t k = 0; k < 4; k++)
      streamer->read(ang_seg.segment_orien[k]);
    // trasform in degrees
    for (std::size_t k = 0; k < 4; k++)
      ang_seg.segment_orien[k] = static_cast<float>(XsMath_rad2deg(static_cast<double>(ang_seg.segment_orien[k])));

    // Store the Angular Velocity in a Vector -> 12 byte	(3 x 4 byte)
    for (std::size_t k = 0; k < 3; k++)
      streamer->read(ang_seg.angular_veloc[k]);
    // trasform in degrees
    for (std::size_t k = 0; k < 3; k++)
      ang_seg.angular_veloc[k] = static_cast<float>(XsMath_rad2deg(static_cast<double>(ang_seg.angular_veloc[k])));

    // Store the Angular Acceleration in a Vector -> 12 byte	(3 x 4 byte)
    for (std::size_t k = 0; k < 3; k++)
      streamer->read(ang_seg.angular_accel[k]);
    // trasform in degrees
    for (std::size_t k = 0; k < 3; k++)
      ang_seg.angular_accel[k] = static_cast<float>(XsMath_rad2deg(static_cast<double>(ang_seg.angular_accel[k])));

    data_.push_back(ang_seg);
  }
}

std::vector<xsens::mvn::AngularSegment> xsens::mvn::AngularSegmentKinematicsDatagram::getData() const
{
  return data_;
}

/*! Print Data datagram in a formatted way
 */
void xsens::mvn::AngularSegmentKinematicsDatagram::printData() const
{
  for (std::size_t i = 0; i < data_.size(); ++i) {
    std::cout << "Segment ID: " << data_.at(i).segment_id << std::endl;
    // Segment orientation quaternion
    std::cout << "Segment orientation: "
              << "(";
    std::cout << "re: " << data_.at(i).segment_orien[0] << ", ";
    std::cout << "i: " << data_.at(i).segment_orien[1] << ", ";
    std::cout << "j: " << data_.at(i).segment_orien[2] << ", ";
    std::cout << "k: " << data_.at(i).segment_orien[3] << ")" << std::endl;

    // Angular Velocity
    std::cout << "Angular velocity: "
              << "(";
    std::cout << "x: " << data_.at(i).angular_veloc[0] << ", ";
    std::cout << "y: " << data_.at(i).angular_veloc[1] << ", ";
    std::cout << "z: " << data_.at(i).angular_veloc[2] << ")" << std::endl;

    // Angular acceleration
    std::cout << "Angular acceleration: "
              << "(";
    std::cout << "x: " << data_.at(i).angular_accel[0] << ", ";
    std::cout << "y: " << data_.at(i).angular_accel[1] << ", ";
    std::cout << "z: " << data_.at(i).angular_accel[2] << ")" << std::endl << std::endl;
  }
}
