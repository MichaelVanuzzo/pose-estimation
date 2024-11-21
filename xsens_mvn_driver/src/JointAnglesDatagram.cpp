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

#include "xsens_mvn_driver/JointAnglesDatagram.h"

/*! \class JointAnglesDatagram
  \brief a Joint Angle datagram (type 0x20)

  Information about each joint is sent as follows.

  4 bytes parent connection identifier: 256 * segment ID + point ID
  4 bytes child connection identifer: 256 * segment ID + point ID
  4 bytes x rotation
  4 bytes y rotation
  4 bytes z rotation

  Total: 20 bytes per joint

  The coordinates use a Z-Up, right-handed coordinate system.
*/

/*! Constructor */
xsens::mvn::JointAnglesDatagram::JointAnglesDatagram()
  : xsens::mvn::Datagram()
{
  setType(xsens::mvn::SPJointAngles);
}

/*! Destructor */
xsens::mvn::JointAnglesDatagram::~JointAnglesDatagram() {}

/*! Deserialize the data from \a arr
  \sa serializeData
*/
void xsens::mvn::JointAnglesDatagram::deserializeData(xsens::mvn::Streamer& inputStreamer)
{
  xsens::mvn::Streamer* streamer = &inputStreamer;

  for (int i = 0; i < dataCount(); ++i) {
    xsens::mvn::JointAngle joint;

    // Parent Connection ID  -> 4 byte
    streamer->read(joint.parent);

    // Child Connection ID -> 4 byte
    streamer->read(joint.child);

    // Store the Rotation in a Vector -> 12 byte	(3 x 4 byte)
    for (std::size_t k = 0; k < 3; k++)
      streamer->read(joint.rotation[k]);

    data_.push_back(joint);
  }
}

std::vector<xsens::mvn::JointAngle> xsens::mvn::JointAnglesDatagram::getData() const
{
  return data_;
}

/*! Print Data datagram in a formatted way
 */
void xsens::mvn::JointAnglesDatagram::printData() const
{
  for (std::size_t i = 0; i < data_.size(); ++i) {
    std::cout << "Parent Connection ID (256 * segment ID + point ID): " << data_.at(i).parent << std::endl;
    std::cout << "Child Connection ID (256 * segment ID + point ID): " << data_.at(i).child << std::endl;
    // Rotation
    std::cout << "Rotation: "
              << "(";
    std::cout << "x: " << data_.at(i).rotation[0] << ", ";
    std::cout << "y: " << data_.at(i).rotation[1] << ", ";
    std::cout << "z: " << data_.at(i).rotation[2] << ")" << std::endl << std::endl;
  }
}
