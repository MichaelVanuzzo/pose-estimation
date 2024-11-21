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

#include "xsens_mvn_driver/ScaleDatagram.h"

/*! \class ScaleDatagram
  Scale information (type 0x10)
  This packet contains scaling information about the character. This information is only useful for MVN Studio, since it
  only applies to a mesh of a specific size. However, there may be a way to put this information to use for other
  meshes.

  The data sent per item is:

  4 bytes segment ID, in the range 1-30
  4 bytes x-offset of segment relative to default position
  4 bytes y-offset of segment relative to default position
  4 bytes z-offset of segment relative to default position

  9x4 bytes matrix containing the rotation and scale of the segment relative to the default
  n bytes containing a null-terminated string with the name of the segment

  Total: unknown, minimum  bytes per segment

  The coordinates use a Z-Up, right-handed coordinate system.
*/

xsens::mvn::ScaleDatagram::ScaleDatagram()
  : xsens::mvn::Datagram()
{
  setType(xsens::mvn::SPMetaScaling);
}

/*! Destructor */
xsens::mvn::ScaleDatagram::~ScaleDatagram() {}

/*! Deserialize the scale packets
  The Scale packets are divided in parts, to avoid exceed the 1500 byte packet size limit. For a normal biped this
  results in a total of 5 packets. To deserialize the packets whe should follow this rules:
  - The first packet contains the null pose definition (T-pose);
  - The points will end up with a varying number per datagram with 0 segments (Points Definitation packets).
  - The last packet is the one that will end up in one datagram with 0 points.
*/
void xsens::mvn::ScaleDatagram::deserializeData(xsens::mvn::Streamer& inputStreamer)
{
  xsens::mvn::Streamer* streamer = &inputStreamer;
  // The first packet contains the null pose definition.

  // 4 bytes: the number of segments as an unsigned integer
  int32_t numberOfSegments = 0;
  streamer->read(numberOfSegments);

  for (int i = 0; i < numberOfSegments; ++i) {
    xsens::mvn::ScaleNullPoseDefinition nullPosDef;

    // String: the name of the segment
    int32_t stringSize = 0;
    streamer->read(stringSize);

    std::string str;
    streamer->read(str, stringSize);
    nullPosDef.segment_name = str;

    // 3-component vector: the position of the origin of the segment in the null pose
    for (int k = 0; k < 3; k++)
      streamer->read(nullPosDef.pos[k]);

    t_pose_.push_back(nullPosDef);
  }

  /* The 0 segments format is used as identifier for "only update, don't discard"
    The points will end up with a varying number per datagram with 0 segments (Points Definitation packets).
  */
  if (numberOfSegments == 0) {
    // 4 bytes containing an unsigned integer: the number of points
    int32_t numberOfPoints = 0;
    streamer->read(numberOfPoints);
    for (int i = 0; i < numberOfPoints; ++i) {
      xsens::mvn::ScalePointDefinition pointDef;

      // 2 bytes: the id of the segment containing the point
      streamer->read(pointDef.segment_id);

      // 2 bytes: the point id of the point within the segment
      streamer->read(pointDef.point_id);

      // The last packet is the one that will end up in one datagram with 0 points.
      if (pointDef.point_id < 0)
        break;

      // String: the name of the segment
      int32_t stringSize = 0;
      streamer->read(stringSize);
      std::string str;
      streamer->read(str, stringSize);
      pointDef.segment_name = str;

      // 4 bytes: unsigned integer containing flags describing the point's characteristics
      streamer->read(pointDef.characteristic_of_point);

      // 3-component vector: the position of the point relative to the segment origin in the null pose
      for (int k = 0; k < 3; k++)
        streamer->read(pointDef.pos[k]);

      point_definitions_.push_back(pointDef);
    }
  }
}

/*! Print Data datagram in a formatted way
 */
void xsens::mvn::ScaleDatagram::printData() const
{
  for (std::size_t i = 0; i < t_pose_.size(); ++i) {
    // For HTC Vive, only show the relevant details
    if (t_pose_.at(i).segment_name.find("HTC Vive") != std::string::npos)
      printViveSegmentData(t_pose_.at(i));
    else
      printSegmentData(t_pose_.at(i));
  }

  for (std::size_t i = 0; i < point_definitions_.size(); ++i) {
    // For HTC Vive, only show the relevant details
    if (point_definitions_.at(i).segment_name.find("HTC Vive") != std::string::npos)
      printVivePointData(point_definitions_.at(i));
    else
      printPointData(point_definitions_.at(i));
  }
}

/*! Print Segment data in a formatted way
 */
void xsens::mvn::ScaleDatagram::printSegmentData(xsens::mvn::ScaleNullPoseDefinition const& s) const
{
  // String: the name of the segment
  std::cout << "Segment: " << s.segment_name;

  // 3-component vector: the position of the origin of the segment in the null pose
  std::cout << "\tPosition: "
            << "(";
  std::cout << "x: " << s.pos[0] << ", ";
  std::cout << "y: " << s.pos[1] << ", ";
  std::cout << "z: " << s.pos[2] << ")" << std::endl;
}

/*! Print Vive Segment data in a formatted way
 */
void xsens::mvn::ScaleDatagram::printViveSegmentData(xsens::mvn::ScaleNullPoseDefinition const& s) const
{
  // String: the name of the segment
  std::cout << "Tracker: " << s.segment_name;

  // 3-component vector: the position of the origin of the segment in the null pose
  std::cout << "\tPosition: "
            << "(";
  std::cout << "x: " << s.pos[0] << ", ";
  std::cout << "y: " << s.pos[1] << ", ";
  std::cout << "z: " << s.pos[2] << ")" << std::endl;
}

/*! Print Point data in a formatted way
 */
void xsens::mvn::ScaleDatagram::printPointData(xsens::mvn::ScalePointDefinition const& p) const
{
  // 2 bytes: the id of the segment containing the point
  std::cout << "Segment ID containing the point: " << p.segment_id << std::endl;

  // 2 bytes: the point id of the point within the segment
  std::cout << "Point ID within the segment: " << p.point_id << std::endl;

  // a string containing the name of the segment
  std::cout << "Point Name: " << p.segment_name << std::endl;

  // 4 bytes: unsigned integer containing flags describing the point's characteristics
  std::cout << "Characteristics of point: " << p.characteristic_of_point << std::endl;

  // 3-compxonent vector: the position of the point relative to the segment origin in the null pose
  std::cout << "Position: "
            << "(";
  std::cout << "x: " << p.pos[0] << ", ";
  std::cout << "y: " << p.pos[1] << ", ";
  std::cout << "z: " << p.pos[2] << ")" << std::endl;
}

/*! Print Vive Point data in a formatted way
 */
void xsens::mvn::ScaleDatagram::printVivePointData(xsens::mvn::ScalePointDefinition const& p) const
{
  // a string containing the name of the segment
  std::cout << "Point name: " << p.segment_name << std::endl;

  // 3-compxonent vector: the position of the point relative to the segment origin in the null pose
  std::cout << "Position: "
            << "(";
  std::cout << "x: " << p.pos[0] << ", ";
  std::cout << "y: " << p.pos[1] << ", ";
  std::cout << "z: " << p.pos[2] << ")" << std::endl;
}
