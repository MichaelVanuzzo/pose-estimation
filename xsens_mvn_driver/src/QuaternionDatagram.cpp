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

#include "xsens_mvn_driver/QuaternionDatagram.h"
#include <xstypes/xsmath.h>

/*! \class QuaternionDatagram
  \brief a Position & Quaternion orientation pose datagram (type 02)

  Information about each segment is sent as follows.

  4 bytes segment ID, in the range 1-30
  4 bytes x-coordinate of sensor position
  4 bytes y-coordinate of sensor position
  4 bytes z-coordinate of sensor position
  4 bytes q1 rotation - sensor rotation quaternion component 1 (re)
  4 bytes q2 rotation - sensor rotation quaternion component 1 (i)
  4 bytes q3 rotation - sensor rotation quaternion component 1 (j)
  4 bytes q4 rotation - sensor rotation quaternion component 1 (k)

  Total: 32 bytes per segment

  The coordinates use a Z-Up, right-handed coordinate system.
 */

/*! Constructor */
xsens::mvn::QuaternionDatagram::QuaternionDatagram()
  : xsens::mvn::Datagram()
{
  setType(xsens::mvn::SPPoseQuaternion);
}

/*! Destructor */
xsens::mvn::QuaternionDatagram::~QuaternionDatagram() {}

/*! Deserialize the data from \a arr
  \sa serializeData
*/
void xsens::mvn::QuaternionDatagram::deserializeData(xsens::mvn::Streamer& inputStreamer)
{
  xsens::mvn::Streamer* streamer = &inputStreamer;

  for (int i = 0; i < dataCount(); ++i) {
    xsens::mvn::Quaternion quat;

    // 4 byte
    streamer->read(quat.segment_id);

    // Store the Sensor Position in a Vector -> 12 byte	(3 x 4 byte)
    // The coordinates use a Z-Up, right-handed coordinate system.
    for (std::size_t k = 0; k < 3; k++)
      streamer->read(quat.position[k]);

    // Store the Quaternion Rotation in a vector -> 16 byte	(4 x 4 byte)
    for (std::size_t k = 0; k < 4; k++)
      streamer->read(quat.orientation[k]);

    // trasform in degrees
    for (std::size_t k = 0; k < 4; k++)
      quat.orientation[k] = static_cast<float>(XsMath_rad2deg(static_cast<double>(quat.orientation[k])));

    data_.push_back(quat);
  }
}

std::vector<xsens::mvn::Quaternion> xsens::mvn::QuaternionDatagram::getData() const
{
  return data_;
}

/*! Print Data datagram in a formatted way
 */
void xsens::mvn::QuaternionDatagram::printData() const
{
  const int bodySegmentMax = bodySegmentCount();
  const int propSegmentMax = bodySegmentMax + propCount();
  const int leftHandSegmentMax = propSegmentMax + fingerTrackingSegmentCount() / 2;
  // const int rightHandSegmentMax = leftHandSegmentMax + fingerTrackingSegmentCount()/2;

  for (std::size_t i = 0; i < data_.size(); ++i) {
    if (static_cast<int>(i) < bodySegmentMax)
      std::cout << "Body Segment (ID): " << data_.at(i).segment_id << std::endl;
    else if (static_cast<int>(i) < propSegmentMax)
      std::cout << "Prop Segment (ID): " << data_.at(i).segment_id << std::endl;
    else if (static_cast<int>(i) < leftHandSegmentMax)
      std::cout << "Left Hand Segment (ID): " << data_.at(i).segment_id - propSegmentMax << std::endl;
    else
      std::cout << "Right Hand Segment (ID): " << data_.at(i).segment_id - leftHandSegmentMax << std::endl;

    // Position
    std::cout << "Segment Position: "
              << "(";
    std::cout << "x: " << data_.at(i).position[0] << ", ";
    std::cout << "y: " << data_.at(i).position[1] << ", ";
    std::cout << "z: " << data_.at(i).position[2] << ")" << std::endl;

    // Quaternion Orientation
    std::cout << "Quaternion Orientation: "
              << "(";
    std::cout << "re: " << data_.at(i).orientation[0] << ", ";
    std::cout << "i: " << data_.at(i).orientation[1] << ", ";
    std::cout << "j: " << data_.at(i).orientation[2] << ", ";
    std::cout << "k: " << data_.at(i).orientation[3] << ")" << std::endl << std::endl;
  }
}
