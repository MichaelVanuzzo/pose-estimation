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

#include "xsens_mvn_driver/ParserManager.h"
#include "xsens_mvn_driver/DatagramHeaders.h"

xsens::mvn::ParserManager::ParserManager() {}

/*! Destructor */
xsens::mvn::ParserManager::~ParserManager() {}

std::shared_ptr<xsens::mvn::Datagram> xsens::mvn::ParserManager::createDgram(xsens::mvn::StreamingProtocol proto)
{
  switch (proto) {
    // case xsens::mvn::SPPoseEuler: //removed because it is not used and with poorly written APIs (EULER_COMMENT)
    // return std::make_shared<xsens::mvn::EulerDatagram>();
    case xsens::mvn::SPPoseQuaternion:
      return std::make_shared<xsens::mvn::QuaternionDatagram>();
    case xsens::mvn::SPPosePositions:
      return std::make_shared<xsens::mvn::PositionDatagram>();
    case xsens::mvn::SPMetaScaling:
      return std::make_shared<xsens::mvn::ScaleDatagram>();
    case xsens::mvn::SPMetaMoreMeta:
      return std::make_shared<xsens::mvn::MetaDatagram>();
    case xsens::mvn::SPJointAngles:
      return std::make_shared<xsens::mvn::JointAnglesDatagram>();
    case xsens::mvn::SPLinearSegmentKinematics:
      return std::make_shared<xsens::mvn::LinearSegmentKinematicsDatagram>();
    case xsens::mvn::SPAngularSegmentKinematics:
      return std::make_shared<xsens::mvn::AngularSegmentKinematicsDatagram>();
    case xsens::mvn::SPTrackerKinematics:
      return std::make_shared<xsens::mvn::TrackerKinematicsDatagram>();
    case xsens::mvn::SPCenterOfMass:
      return std::make_shared<xsens::mvn::CenterOfMassDatagram>();
    case xsens::mvn::SPTimeCode:
      return std::make_shared<xsens::mvn::TimeCodeDatagram>();

    default:
      return nullptr;
  }
}

/*! Read single datagram from the incoming stream */
std::shared_ptr<xsens::mvn::Datagram> xsens::mvn::ParserManager::readDatagram(const XsByteArray& data)
{
  xsens::mvn::StreamingProtocol type =
    static_cast<xsens::mvn::StreamingProtocol>(xsens::mvn::Datagram::messageType(data));
  std::shared_ptr<xsens::mvn::Datagram> datagram = createDgram(type);

  if (datagram != nullptr) {
    datagram->deserialize(data);
    // note that this can cause a lot of console spam
    // datagram->printHeader();
    // datagram->printData();
  }
  else {
    XsString str(data.size(), reinterpret_cast<const char*>(data.data()));
    // std::cout << "Unhandled datagram: " << str.c_str() << std::endl;
  }
  return datagram;
}
