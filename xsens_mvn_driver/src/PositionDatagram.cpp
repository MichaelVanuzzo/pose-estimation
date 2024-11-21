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

#include "xsens_mvn_driver/PositionDatagram.h"

/*! \class PositionDatagram

  Point position data (type 03)
  Information about each point is sent as follows.
  This data type is intended to emulate a Virtual (optical) Marker Set.

  4 bytes point identifier, this is 256 x the segment ID + the point ID
  4 bytes x�coordinate of point position
  4 bytes y�coordinate of point position
  4 bytes z�coordinate of point position

  Total: 16 bytes per point

  The coordinates use a Y-Up, right-handed coordinate system.
*/

/*! Constructor */
xsens::mvn::PositionDatagram::PositionDatagram()
  : xsens::mvn::Datagram()
{
  setType(xsens::mvn::SPPosePositions);
}

/*! Destructor */
xsens::mvn::PositionDatagram::~PositionDatagram() {}

/*! Deserialize the data from \a arr
    \sa serializeData
*/
void xsens::mvn::PositionDatagram::deserializeData(xsens::mvn::Streamer& inputStreamer)
{
  xsens::mvn::Streamer* streamer = &inputStreamer;

  for (int i = 0; i < dataCount(); ++i) {
    xsens::mvn::VirtualMarker marker;

    // Store the segement Id -> 4 byte
    streamer->read(marker.virtual_marker_id);

    // Store the Point Position in a Vector -> 12 byte	(3 x 4 byte)
    // The coordinates use a Y-Up, right-handed coordinate system.
    for (std::size_t k = 0; k < 3; k++)
      streamer->read(marker.point_pos[k]);

    for (std::size_t k = 0; k < 3; k++)
      marker.point_pos[k] /= EULERPOSITIONSCALE;

    convertFromYupToZup(&marker.point_pos);

    data_.push_back(marker);
  }
}

std::vector<xsens::mvn::VirtualMarker> xsens::mvn::PositionDatagram::getData() const
{
  return data_;
}

/*! Print Data datagram in a formatted way
 */
void xsens::mvn::PositionDatagram::printData() const
{
  for (std::size_t i = 0; i < data_.size(); ++i) {
    std::cout << "Segment ID (256 * segment ID + point ID): " << data_.at(i).virtual_marker_id << std::endl;
    // Point Position
    std::cout << "Point Position: "
              << "(";
    std::cout << "x: " << data_.at(i).point_pos[0] << ", ";
    std::cout << "y: " << data_.at(i).point_pos[1] << ", ";
    std::cout << "z: " << data_.at(i).point_pos[2] << ")" << std::endl << std::endl;
  }
}
