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

#include "xsens_mvn_driver/Datagram.h"
#include <xstypes/xstimestamp.h>

/*! \class Datagram

  Deserialize the data. The header data is interpreted by this class.

  \param[in] arr The data array. This is the data part of the datagram, stripped from the header.
  \param[in] precision The floating point precision. By default this is set to single precision.

  \see MVN Studio real-time network streaming protocol specification
*/

const float xsens::mvn::Datagram::EULERPOSITIONSCALE = 100.0;

xsens::mvn::Datagram::Datagram()
  : header_("MXTP00")
  , sample_counter_(0)
  , frame_time_(0)
  , avatar_id_(0)
  , data_count_(0)
  , dgram_counter_(0x80)

  , body_segment_count_(23)
  , prop_count_(0)
  , finger_tracking_segment_count_(40)

  , data_size_(0)
{
  initMap(packets_name_);
}

/*! Destructor */
xsens::mvn::Datagram::~Datagram() {}

/*! The data dimension of the datagram */
int xsens::mvn::Datagram::getDataSize() const
{
  return data_size_;
}

/*! The datagrams message type */
int xsens::mvn::Datagram::messageType(const XsByteArray& array)
{
  if (array[0] == '{')
    return xsens::mvn::SPUnknown;

  try {
    std::stringstream tp;
    // extract the 5th and 6th digits that represent the code of the packet
    tp << array[4] << array[5];
    std::string type;
    tp >> type;
    // convert to hex
    int sp = std::stoi(type, nullptr, 16);

    return sp;
  }
  catch (...) {
    return xsens::mvn::SPUnknown;
  }
}

/*! The datagrams message type */
int xsens::mvn::Datagram::messageType() const
{
  std::string header = header_;
  std::string type = header.substr(4, header.size() - 4);
  int sp = std::stoi(type, nullptr, 16);

  return sp;
}

/*! Set the type of the message */
void xsens::mvn::Datagram::setType(xsens::mvn::StreamingProtocol proto)
{
  std::stringstream hexSS;
  hexSS.width(2);
  hexSS.fill('0');
  hexSS << std::hex << proto;
  header_ = "MXTP" + hexSS.str();
}

/*! Deserializes the datagram from given byte array \a arr.
 */
bool xsens::mvn::Datagram::deserialize(const XsByteArray& arr)
{
  xsens::mvn::Streamer streamer(arr);
  std::string messageType;

  // extract only the byte for the header (24 bytes)
  streamer.read(messageType, 6); // 6 bytes
  streamer.read(sample_counter_); // 4 bytes
  streamer.read(dgram_counter_); // 1 byte
  streamer.read(data_count_); // 1 byte
  streamer.read(frame_time_); // 4 bytes
  streamer.read(avatar_id_); // 1 byte

  streamer.read(body_segment_count_); // 1 byte, introduced in MVN 2019 / 2018.3 beta
  streamer.read(prop_count_); // 1 byte, introduced in MVN 2019 / 2018.3 beta
  streamer.read(finger_tracking_segment_count_); // 1 byte, introduced in MVN 2019 / 2018.3 beta

  uint8_t reserved;
  streamer.read(reserved); // 1 byte
  streamer.read(reserved); // 1 byte

  streamer.read(data_size_); // 2 bytes, introduced in MVN 2018

  // deserialize the data part of the Packet
  deserializeData(streamer);

  return true;
}

void xsens::mvn::Datagram::printHeader() const
{
  std::cout << "\n************* " << decode(static_cast<xsens::mvn::StreamingProtocol>(messageType())) << "("
            << static_cast<int>(avatarId()) << ")"
            << " [" << static_cast<int>(datagramCounter()) << "] " << getDataSize() << " bytes *************"

            << "\nNumber of items: " << static_cast<int>(dataCount()) << "\tSample counter: " << sampleCounter()
            << "\tFrame Time: " << frameTime()

            << "\nBody Segment Count: " << bodySegmentCount() << "\tProp Count: " << propCount()
            << "\tFingerTS Count: " << fingerTrackingSegmentCount() << std::endl;
}

/*! Return the avatar ID

  MVN Studio now supports multiple avatars in one viewport. This byte specifies to which avatar the data belongs. In a
  single-avatar setup this value will always be 0. In multi-avatar cases, they will usually be incremental. However,
  especially during live streaming, one of the avatars may disconnect and stop sending data while others will continue
  so the receiver should be able to handle this. Each avatar will send its own full packet.

  \sa setAvatarId
*/
uint8_t xsens::mvn::Datagram::avatarId() const
{
  return avatar_id_;
}

/*! Return the amount of data items in this datagram

  The number of items is stored as an 8-bit unsigned integer value. This number indicates the number of segments or
  points that are contained in the packet. Note that this number is not necessarily equal to the total number of sensors
  that were being captured at the sampling instance if the motion capture data was split up into several datagrams. This
  number may instead be used to verify that the entire UDP datagram has been fully received by calculating the expected
  size of the datagram and comparing it to the actual size of the datagram.
*/
uint8_t xsens::mvn::Datagram::dataCount() const
{
  return data_count_;
}

/*! Set the number of items in this packet */
void xsens::mvn::Datagram::setDataCount(uint8_t c)
{
  data_count_ = c;
}

/*! The sample counter is a 32-bit unsigned integer value which is incremented by one each time a new set of motion
 * sensor data is sampled and sent away. Note that the sample counter is not to be interpreted as a time code, since the
 * sender may skip frames. */
int32_t xsens::mvn::Datagram::sampleCounter() const
{
  return sample_counter_;
}

/*! Return the datagram counter

The size of a UDP datagram is usually limited by the MTU (maximum transmission unit, approx. 1500 bytes) of the
underlying Ethernet network. In nearly all cases the entire motion data that was collected at one sampling instance will
fit into a single UDP datagram. However, if the amount of motion data becomes too large then the data is split up into
several datagrams.

If motion data is split up into several datagrams then the datagrams receive index numbers starting at zero.

The datagram counter is a 7-bit unsigned integer value which stores this index number.
The most significant bit of the datagram counter byte is used to signal that this datagram is the last one belonging to
that sampling instance. For example, if motion data is split up into three datagrams then their datagram counters will
have the values 0, 1 and 0x82 (hexadecimal). If all data fits into one UDP datagram (the usual case) then the datagram
counter will be equal to 0x80 (hexadecimal).

The sample counter mentioned above can be used to identify which datagrams belong to the same sampling instance because
they must all carry the same sample counter value but different datagram counters. This also means that the combination
of sample counter and datagram counter values is unique for each UDP datagram containing (part of the) motion data.

*/
uint8_t xsens::mvn::Datagram::datagramCounter() const
{
  return dgram_counter_;
}

/*! The frametime associated with this datagram

  MVN Studio contains a clock which starts running at the start of a recording. The clock measures the elapsed time in
  milliseconds. Whenever new captured data is sampled the current value of the clock is sampled as well and is stored
  inside the datagram(s) as a 32-bit unsigned integer value representing a time code.
*/
int32_t xsens::mvn::Datagram::frameTime() const
{
  return frame_time_;
}

/*! Map the StreamingProtocol names to a user friendly version
 */
void xsens::mvn::Datagram::initMap(std::map<int, std::string>& map)
{
  // map[SPPoseEuler] = "Position + Orientation (Euler)"; //removed because it is not used and with poorly written APIs
  // (EULER_COMMENT)
  map[xsens::mvn::SPPoseQuaternion] = "Position + Orientation (Quaternion)";
  map[xsens::mvn::SPPosePositions] = "Virtual Optical Marker Set";
  map[xsens::mvn::SPJackProcessSimulate] = "Siemens Tecnomatix";
  map[xsens::mvn::SPPoseUnity3D] = "Unity 3D";

  map[xsens::mvn::SPMetaMoreMeta] = "Character Meta Data";
  map[xsens::mvn::SPMetaScaling] = "Scaling Data";

  map[xsens::mvn::SPJointAngles] = "Joint Angles";
  map[xsens::mvn::SPLinearSegmentKinematics] = "Linear Segment Kinematics";
  map[xsens::mvn::SPAngularSegmentKinematics] = "Angular Segment Kinematics";
  map[xsens::mvn::SPTrackerKinematics] = "Tracker Kinematics";
  map[xsens::mvn::SPCenterOfMass] = "Center of Mass";
  map[xsens::mvn::SPTimeCode] = "Time Code";
}

/*! Convert the StreamingProtocol to user frindly string name
 */
std::string xsens::mvn::Datagram::decode(xsens::mvn::StreamingProtocol proto) const
{
  if (packets_name_.find(proto) != packets_name_.end()) {
    // element found;
    return packets_name_.find(proto)->second;
  }
  return std::string();
}

void xsens::mvn::Datagram::convertFromYupToZup(std::vector<float>* vector) const
{
  // Covert the coordinates to Z-Up
  float x = vector->at(0);
  float y = vector->at(1);
  float z = vector->at(2);

  vector->at(0) = z;
  vector->at(1) = x;
  vector->at(2) = y;
}
