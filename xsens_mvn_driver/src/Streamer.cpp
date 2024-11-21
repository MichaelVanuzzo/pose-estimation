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

#include "xsens_mvn_driver/Streamer.h"

/*!
  Intel processors use "Little Endian" byte order:

  Base_Address+0 Byte0
  Base_Address+1 Byte1
  Base_Address+2 Byte2
  Base_Address+3 Byte3

  -------------------------
  "Big Endian" :

  Base_Address+0 Byte3
  Base_Address+1 Byte2
  Base_Address+2 Byte1
  Base_Address+3 Byte0
*/

xsens::mvn::Streamer::Streamer(const XsByteArray& arr)
  : offset_(0)
{
  // reference to the real data
  array_ = &arr;

  // check Endianess
  int num = 1;
  if (*reinterpret_cast<char*>(&num) == 1) {
    endianess_ = Little_Endian;
  }
  else {
    endianess_ = Big_Endian;
  }
}

/*! Destructor */
xsens::mvn::Streamer::~Streamer() {}

/*! Extract 4 byte from the ByteArray and Store the value into a int32_t (4 byte) variable */
void xsens::mvn::Streamer::read(int32_t& destination)
{
  char byte_array[4];

  // copy part of the original byte array into a temp array
  memcpy(byte_array, array_->data() + offset_, sizeof(destination));

  if (endianess_ == Little_Endian)
    destination =
      (byte_array[0] << 24) | ((byte_array[1] & 0xff) << 16) | ((byte_array[2] & 0xff) << 8) | (byte_array[3] & 0xff);
  else
    destination =
      (byte_array[3] << 24) | ((byte_array[2] & 0xff) << 16) | ((byte_array[1] & 0xff) << 8) | (byte_array[0] & 0xff);

  // increase the index
  offset_ += 4;
}

/*! Extract 1 byte from the ByteArray and Store the value into a int8_t (1 byte) variable */
void xsens::mvn::Streamer::read(int8_t& destination)
{
  int8_t res;

  memcpy(&res, array_->data() + offset_, 1);
  destination = static_cast<int8_t>(static_cast<int>(res) & 0xFF);

  // increase the index
  offset_++;
}

/*! Extract 2 byte from the ByteArray and Store the value into a int16_t (2 byte) variable */
void xsens::mvn::Streamer::read(int16_t& destination)
{
  char byte_array[2];

  // copy part of the original byte array into a temp array
  memcpy(byte_array, array_->data() + offset_, 2);

  if (endianess_ == Little_Endian)
    destination = static_cast<int16_t>(((byte_array[0] & 0xff) << 8) | (byte_array[1] & 0xff));
  else
    destination = static_cast<int16_t>(((byte_array[1] & 0xff) << 8) | (byte_array[0] & 0xff));

  // increase the index
  offset_ += 2;
}

/*! Extract 2 byte from the ByteArray and Store the value into a uint16_t (2 byte) variable */
void xsens::mvn::Streamer::read(uint16_t& destination)
{
  uint8_t byte_array[2];

  // copy part of the original byte array into a temp array
  memcpy(byte_array, array_->data() + offset_, 2);

  if (endianess_ == Little_Endian)
    destination = static_cast<uint16_t>(((byte_array[0] & 0xff) << 8) | (byte_array[1] & 0xff));
  else
    destination = static_cast<uint16_t>(((byte_array[1] & 0xff) << 8) | (byte_array[0] & 0xff));

  // increase the index
  offset_ += 2;
}

/*! Extract 1 byte from the ByteArray and Store the value into a uint8_t (1 byte) variable */
void xsens::mvn::Streamer::read(uint8_t& destination)
{
  uint8_t res;

  memcpy(&res, array_->data() + offset_, 1);
  destination = static_cast<int>(res) & 0xFF;

  // increase the index
  offset_++;
}

/*! Extract 4 byte from the ByteArray and Store the value into a float (4 byte) variable */
void xsens::mvn::Streamer::read(float& destination)
{
  float output = 0.0;

  unsigned char byte_array[4];
  // copy part of the original byte array into a temp array
  memcpy(&byte_array, array_->data() + offset_, sizeof(destination));

  if (endianess_ == Little_Endian) {
    *(reinterpret_cast<unsigned char*>(&output) + 3) = byte_array[0];
    *(reinterpret_cast<unsigned char*>(&output) + 2) = byte_array[1];
    *(reinterpret_cast<unsigned char*>(&output) + 1) = byte_array[2];
    *(reinterpret_cast<unsigned char*>(&output) + 0) = byte_array[3];
  }
  else {
    *(reinterpret_cast<unsigned char*>(&output) + 3) = byte_array[3];
    *(reinterpret_cast<unsigned char*>(&output) + 2) = byte_array[2];
    *(reinterpret_cast<unsigned char*>(&output) + 1) = byte_array[1];
    *(reinterpret_cast<unsigned char*>(&output) + 0) = byte_array[0];
  }

  destination = output;

  // increase the index
  offset_ += 4;
}

/*! Extract "size" byte from the ByteArray and Store the value into a string variable */
void xsens::mvn::Streamer::read(std::string& str, int numChars)
{
  char* buffer = new char[static_cast<std::size_t>(numChars) + 1];

  memcpy(buffer, array_->data() + offset_, static_cast<std::size_t>(numChars));
  buffer[numChars] = '\0';

  str = buffer;
  delete[] buffer;

  // increase the index
  offset_ += numChars;
}
