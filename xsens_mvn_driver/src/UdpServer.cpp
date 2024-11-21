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

#include "xsens_mvn_driver/UdpServer.h"

// DWORD WINAPI udpThreadFunc(LPVOID param)
//{
//    UdpServer* server = (UdpServer*) param;
//    server->readMessages();
//    return 0;
//}

xsens::mvn::UdpServer::UdpServer(XsString address, uint16_t port)
//    : started_(false)
//    , stopping_(false)
{
  port_ = port;
  host_name_ = address;

  parser_manager_.reset(new xsens::mvn::ParserManager());
  socket_.reset(new XsSocket(IpProtocol::IP_UDP, NetworkLayerProtocol::NLP_IPV4));

  XsResultValue res = socket_->bind(host_name_, port_);

  if (res == XRV_OK)
    //        startThread();
    std::cout << "Waiting to receive packets from the client on port " << port_ << " ..." << std::endl << std::endl;
  else
    std::cout << "Failed to bind..." << std::endl;
}

xsens::mvn::UdpServer::~UdpServer()
{
  std::cout << "Stopping receiving packets..." << std::endl << std::endl;
  //    stopThread();
}

std::shared_ptr<xsens::mvn::Datagram> xsens::mvn::UdpServer::readMessagesRos2()
{
  std::shared_ptr<xsens::mvn::Datagram> datagram = nullptr;
  socket_->read(buffer);
  if (buffer.size() > 0)
    datagram = parser_manager_->readDatagram(buffer);
  buffer.clear();
  return datagram;
}

// void UdpServer::readMessages()
//{
//    XsByteArray buffer;

//    std::cout << "Waiting to receive packets from the client on port " << port_ << " ..." << std::endl << std::endl;

//    while (!stopping_)
//    {
//        //std::cout << ".";
//        int rv = socket_->read(buffer);
//        if (buffer.size() > 0)
//            parserManager_->readDatagram(buffer);

//        buffer.clear();
//        XsTime::msleep(1);
//    }

//    std::cout << "Stopping receiving packets..." << std::endl << std::endl;

//    stopping_ = false;
//    started_ = false;
//}

// void UdpServer::startThread()
//{
//    if (started_)
//        return;

//    started_ = true;
//    stopping_ = false;
//    xsStartThread(udpThreadFunc, this, 0);
//}

// void UdpServer::stopThread()
//{
//    if (!started_)
//        return;
//    stopping_ = true;
//    while (started_)
//        XsTime::msleep(10);
//}
