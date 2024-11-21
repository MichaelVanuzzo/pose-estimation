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

#include "xsens_mvn_driver/EulerDatagram.h"
#include <xstypes/xseuler.h>
#include <xstypes/xsquaternion.h>

/*! \class EulerDatagram
  \brief a Position & Euler orientation pose datagram (type 01)

  Segment data Euler (type 01)
  Information about each segment is sent as follows.

  4 bytes segment ID, in the range 1-30
  4 bytes x of segment position
  4 bytes y of segment position
  4 bytes z of segment position
  4 bytes x of segment rotation
  4 bytes y of segment rotation
  4 bytes z of segment rotation

  Total: 28 bytes per segment

  The coordinates use a Y-Up, right-handed coordinate system.
*/

/*! Constructor */
xsens::mvn::EulerDatagram::EulerDatagram()
  : xsens::mvn::Datagram()
{
  setType(xsens::mvn::SPPoseEuler);
}

/*! Destructor */
xsens::mvn::EulerDatagram::~EulerDatagram() {}

/*! Deserialize the data from \a arr
  \sa serializeData
*/
void xsens::mvn::EulerDatagram::deserializeData(xsens::mvn::Streamer& inputStreamer)
{
  xsens::mvn::Streamer* streamer = &inputStreamer;

  for (int i = 0; i < dataCount(); ++i) {
    xsens::mvn::Euler euler;
    float rotation[3];
    XsQuaternion quaternion;
    XsQuaternion tempQuat;

    // Store the segement Id -> 4 byte
    streamer->read(euler.segment_id);

    // Store the position in a Vector. The coordinates use a Y-Up
    for (std::size_t k = 0; k < 3; k++)
      streamer->read(euler.pos[k]);

    for (std::size_t k = 0; k < 3; k++)
      euler.pos[k] /= EULERPOSITIONSCALE;

    // Covert the coordinates to Z-Up
    convertFromYupToZup(&euler.pos);

    // The rotation is based to the coordinates Y-Up
    for (int k = 0; k < 3; k++)
      streamer->read(rotation[k]);

    // create Euler vector based from the rotation cordinates
    XsEuler xs_euler(
      static_cast<double>(rotation[0]), static_cast<double>(rotation[1]), static_cast<double>(rotation[2]));

    // convert the Euler vector to quaternion
    quaternion.fromEulerAngles(xs_euler);

    // create a quaternion with the inverted components (x,y,z)
    tempQuat = XsQuaternion(quaternion[0], quaternion[3], quaternion[1], quaternion[2]);

    // covert from Euler to Quaternion again
    xs_euler.fromQuaternion(tempQuat);

    euler.rotation[0] = static_cast<float>(xs_euler[0]);
    euler.rotation[1] = static_cast<float>(xs_euler[1]);
    euler.rotation[2] = static_cast<float>(xs_euler[2]);

    data_.push_back(euler);
  }
}

std::vector<xsens::mvn::Euler> xsens::mvn::EulerDatagram::getData() const
{
  return data_;
}

/*! Print Data datagram in a formatted way
 */
void xsens::mvn::EulerDatagram::printData() const
{
  for (std::size_t i = 0; i < data_.size(); ++i) {
    std::cout << "Segment ID: " << data_.at(i).segment_id << std::endl;

    // Position
    std::cout << "Segment Position: "
              << "(";
    std::cout << "x: " << data_.at(i).pos[0] << ", ";
    std::cout << "y: " << data_.at(i).pos[1] << ", ";
    std::cout << "z: " << data_.at(i).pos[2] << ")" << std::endl;

    // Orientation
    std::cout << "Segment rotation: "
              << "(";
    std::cout << "x: " << data_.at(i).rotation[0] << ", ";
    std::cout << "y: " << data_.at(i).rotation[1] << ", ";
    std::cout << "z: " << data_.at(i).rotation[2] << ")" << std::endl << std::endl;
  }
}
