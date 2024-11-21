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

#ifndef xsens_mvn_driver_Datagram_h
#define xsens_mvn_driver_Datagram_h

#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <vector>

#include "xsens_mvn_driver/Streamer.h"

namespace xsens {
  namespace mvn {

    enum StreamingProtocol
    {
      SPPoseEuler = 0x01,
      SPPoseQuaternion = 0x02,
      SPPosePositions = 0x03,
      SPJackProcessSimulate = 0x04,
      SPPoseUnity3D = 0x05,

      // meta data
      // SPMetaScaling = 0x10,		// obsolete protocol
      // SPMetaPropInfo = 0x11,	// obsolete protocol
      SPMetaMoreMeta = 0x12,
      SPMetaScaling = 0x13,

      // additional information
      SPJointAngles = 0x20,
      SPLinearSegmentKinematics = 0x21,
      SPAngularSegmentKinematics = 0x22,
      SPTrackerKinematics = 0x23,
      SPCenterOfMass = 0x24,
      SPTimeCode = 0x25,

      SPUnknown = 0 // different kind of protocol than the above, example: {"type":"transport","value":"record"}
    };

    class Datagram
    {
    public:
      Datagram();
      virtual ~Datagram();

      bool deserialize(const XsByteArray& arr);
      void setDataCount(uint8_t c);
      void setType(StreamingProtocol proto);
      int32_t messageType() const;
      int32_t sampleCounter() const;
      int32_t frameTime() const;
      uint8_t avatarId() const;
      uint8_t dataCount() const;
      uint8_t datagramCounter() const;

      inline int bodySegmentCount() const { return body_segment_count_; }
      inline int propCount() const { return prop_count_; }
      inline int fingerTrackingSegmentCount() const { return finger_tracking_segment_count_; }

      static int messageType(const XsByteArray& arr);
      std::string decode(StreamingProtocol proto) const;

      void convertFromYupToZup(std::vector<float>* vector) const;

      void printHeader() const;
      virtual void printData() const = 0;

    protected:
      virtual void deserializeData(Streamer& inputStreamer) = 0;
      static const float EULERPOSITIONSCALE;

    private:
      std::string header_;
      int32_t sample_counter_;
      int32_t frame_time_;
      uint8_t avatar_id_;
      uint8_t data_count_;
      uint8_t dgram_counter_;

      uint8_t body_segment_count_;
      uint8_t prop_count_;
      uint8_t finger_tracking_segment_count_;

      uint16_t data_size_;

      int getDataSize() const;
      void initMap(std::map<int, std::string>& map);
      std::map<int, std::string> packets_name_;
    };

  } // namespace mvn
} // namespace xsens

#endif
