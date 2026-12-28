//  Copyright 2026 Walter Lucetti
//
//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.
////////////////////////////////////////////////////////////////////////////////

#ifndef USB_TRANSPORT_HPP_
#define USB_TRANSPORT_HPP_

#include <cstdint>
#include <string>
#include <vector>

struct libusb_context;
struct libusb_device_handle;

namespace dcdc
{

/// \brief Result of the operations on the converter
enum class Error
{
  NONE,           //!< Success
  NOT_FOUND,      //!< No converter connected
  ACCESS_DENIED,  //!< Missing permissions on the USB device
  BUSY,           //!< The converter is used by another process
  TIMEOUT,        //!< The converter did not reply
  IO,             //!< Generic USB error, or converter unplugged
  INVALID_REPLY,  //!< Unexpected data received
  REJECTED,       //!< The converter replied with an error code
  OUT_OF_RANGE    //!< Value not allowed, nothing sent to the converter
};

std::string toString(Error err);

/// \brief Raw message exchange with the converter
class UsbTransport
{
public:
  virtual ~UsbTransport() = default;

  virtual Error open() = 0;
  virtual void close() = 0;
  virtual bool isOpen() const = 0;
  virtual Error write(const std::vector<uint8_t> & data, int timeout_msec) = 0;
  virtual Error read(std::vector<uint8_t> & data, int timeout_msec) = 0;
};

/// \brief Implementation of the transport based on libusb-1.0
class LibusbTransport : public UsbTransport
{
public:
  LibusbTransport() = default;
  ~LibusbTransport() override;

  LibusbTransport(const LibusbTransport &) = delete;
  LibusbTransport & operator=(const LibusbTransport &) = delete;

  /// \brief Open the first converter found
  Error open() override;
  void close() override;
  bool isOpen() const override {return _handle != nullptr;}
  Error write(const std::vector<uint8_t> & data, int timeout_msec) override;
  Error read(std::vector<uint8_t> & data, int timeout_msec) override;

private:
  libusb_context * _ctx = nullptr;
  libusb_device_handle * _handle = nullptr;
  bool _claimed = false;
};

}  // namespace dcdc

#endif  // USB_TRANSPORT_HPP_
