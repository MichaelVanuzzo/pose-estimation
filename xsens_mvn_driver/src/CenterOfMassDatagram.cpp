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

#include "xsens_mvn_driver/CenterOfMassDatagram.h"

/*! \class CenterOfMassDatagram
  \brief a Center of Mass datagram (type 0x24)

  Information about the segment of mass is sent as follows.

  4 bytes x-coordinate of position
  4 bytes y-coordinate of position
  4 bytes z-coordinate of position

  Total: 12 bytes

  The coordinates use a Z-Up, right-handed coordinate system.
 */

/*! Constructor */
xsens::mvn::CenterOfMassDatagram::CenterOfMassDatagram()
  : xsens::mvn::Datagram()
{
  setType(xsens::mvn::SPCenterOfMass);
}

/*! Destructor */
xsens::mvn::CenterOfMassDatagram::~CenterOfMassDatagram() {}

/*! Deserialize the data from \a arr
  \sa serializeData
*/
void xsens::mvn::CenterOfMassDatagram::deserializeData(xsens::mvn::Streamer& inputStreamer)
{
  xsens::mvn::Streamer* streamer = &inputStreamer;

  // extract the coordinates of the position
  for (std::size_t k = 0; k < 3; k++)
    streamer->read(data_.pos[k]);

  // extract the coordinates of the velocity
  for (std::size_t k = 0; k < 3; k++)
    streamer->read(data_.vel[k]);

  // extract the coordinates of the acc
  for (std::size_t k = 0; k < 3; k++)
    streamer->read(data_.acc[k]);
}

xsens::mvn::CenterOfMass xsens::mvn::CenterOfMassDatagram::getData() const
{
  return data_;
}

/*! Print Data datagram in a formatted way
 */
void xsens::mvn::CenterOfMassDatagram::printData() const
{
  std::cout << "Center of Mass Position: "
            << "(";
  std::cout << "x: " << data_.pos[0] << ", ";
  std::cout << "y: " << data_.pos[1] << ", ";
  std::cout << "z: " << data_.pos[2] << ")" << std::endl << std::endl;

  std::cout << "Center of Mass Velocity: "
            << "(";
  std::cout << "x: " << data_.vel[0] << ", ";
  std::cout << "y: " << data_.vel[1] << ", ";
  std::cout << "z: " << data_.vel[2] << ")" << std::endl << std::endl;

  std::cout << "Center of Mass Acceleration: "
            << "(";
  std::cout << "x: " << data_.acc[0] << ", ";
  std::cout << "y: " << data_.acc[1] << ", ";
  std::cout << "z: " << data_.acc[2] << ")" << std::endl << std::endl;
}
