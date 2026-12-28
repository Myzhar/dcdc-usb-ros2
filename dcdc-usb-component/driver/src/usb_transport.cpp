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

#include "usb_transport.hpp"

#include <libusb.h>

#include <utility>

#include "dcdc_usb_protocol.hpp"

namespace dcdc
{

namespace
{
constexpr int USB_INTERFACE = 0;
constexpr int USB_CONFIGURATION = 1;
constexpr uint8_t ENDPOINT_OUT = LIBUSB_ENDPOINT_OUT | 1;
constexpr uint8_t ENDPOINT_IN = LIBUSB_ENDPOINT_IN | 1;
constexpr uint8_t HID_SET_IDLE = 0x0A;
constexpr unsigned int SETUP_TIMEOUT_MSEC = 1000;
constexpr size_t READ_BUFFER_SIZE = 64;  // Max packet size of a full speed interrupt endpoint

Error fromLibusb(int err)
{
  switch (err) {
    case LIBUSB_SUCCESS:
      return Error::NONE;
    case LIBUSB_ERROR_ACCESS:
      return Error::ACCESS_DENIED;
    case LIBUSB_ERROR_BUSY:
      return Error::BUSY;
    case LIBUSB_ERROR_TIMEOUT:
      return Error::TIMEOUT;
    default:
      return Error::IO;
  }
}
}  // namespace

std::string toString(Error err)
{
  switch (err) {
    case Error::NONE:
      return "no error";
    case Error::NOT_FOUND:
      return "converter not found";
    case Error::ACCESS_DENIED:
      return "access denied, check the udev rules";
    case Error::BUSY:
      return "converter used by another process";
    case Error::TIMEOUT:
      return "communication timeout";
    case Error::IO:
      return "USB communication error";
    case Error::INVALID_REPLY:
      return "invalid reply";
    case Error::REJECTED:
      return "command rejected by the converter";
    case Error::OUT_OF_RANGE:
      return "value out of range";
  }
  return "unknown error";
}

LibusbTransport::~LibusbTransport()
{
  close();
}

Error LibusbTransport::open()
{
  close();

  // A private context: other components of the same process can use libusb
  int res = libusb_init(&_ctx);
  if (res != LIBUSB_SUCCESS) {
    _ctx = nullptr;
    return Error::IO;
  }

  // ----> Search the converter
  // Note: `libusb_open_device_with_vid_pid` does not report why the opening fails
  libusb_device ** list = nullptr;
  const ssize_t count = libusb_get_device_list(_ctx, &list);
  Error err = count < 0 ? Error::IO : Error::NOT_FOUND;
  for (ssize_t i = 0; i < count; i++) {
    libusb_device_descriptor desc;
    if (libusb_get_device_descriptor(list[i], &desc) != LIBUSB_SUCCESS ||
      desc.idVendor != protocol::USB_VID || desc.idProduct != protocol::USB_PID)
    {
      continue;
    }
    res = libusb_open(list[i], &_handle);
    err = fromLibusb(res);
    if (res == LIBUSB_SUCCESS) {
      break;
    }
    _handle = nullptr;
  }
  if (list) {
    libusb_free_device_list(list, 1);
  }
  if (err != Error::NONE) {
    close();
    return err;
  }
  // <---- Search the converter

  // ----> Setup
  // The converter is a HID device: the kernel driver is detached when the interface is claimed
  // and attached again when it is released
  libusb_set_auto_detach_kernel_driver(_handle, 1);

  int config = 0;
  res = libusb_get_configuration(_handle, &config);
  if (res == LIBUSB_SUCCESS && config != USB_CONFIGURATION) {
    res = libusb_set_configuration(_handle, USB_CONFIGURATION);
  }
  if (res == LIBUSB_SUCCESS) {
    res = libusb_claim_interface(_handle, USB_INTERFACE);
    _claimed = res == LIBUSB_SUCCESS;
  }
  if (res != LIBUSB_SUCCESS) {
    close();
    return fromLibusb(res);
  }

  // Send data only on request. This HID request is optional: the result is not relevant.
  libusb_control_transfer(
    _handle,
    LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_CLASS | LIBUSB_RECIPIENT_INTERFACE,
    HID_SET_IDLE, 0, USB_INTERFACE, nullptr, 0, SETUP_TIMEOUT_MSEC);
  // <---- Setup

  return Error::NONE;
}

void LibusbTransport::close()
{
  if (_handle) {
    if (_claimed) {
      libusb_release_interface(_handle, USB_INTERFACE);
    }
    libusb_close(_handle);
  }
  _claimed = false;
  _handle = nullptr;

  if (_ctx) {
    libusb_exit(_ctx);
  }
  _ctx = nullptr;
}

Error LibusbTransport::write(const std::vector<uint8_t> & data, int timeout_msec)
{
  if (!_handle) {
    return Error::NOT_FOUND;
  }

  std::vector<uint8_t> buf(data);
  int transferred = 0;
  const int res = libusb_interrupt_transfer(
    _handle, ENDPOINT_OUT, buf.data(), static_cast<int>(buf.size()), &transferred,
    static_cast<unsigned int>(timeout_msec));
  if (res != LIBUSB_SUCCESS) {
    return fromLibusb(res);
  }
  return transferred == static_cast<int>(buf.size()) ? Error::NONE : Error::IO;
}

Error LibusbTransport::read(std::vector<uint8_t> & data, int timeout_msec)
{
  data.clear();
  if (!_handle) {
    return Error::NOT_FOUND;
  }

  std::vector<uint8_t> buf(READ_BUFFER_SIZE);
  int transferred = 0;
  const int res = libusb_interrupt_transfer(
    _handle, ENDPOINT_IN, buf.data(), static_cast<int>(buf.size()), &transferred,
    static_cast<unsigned int>(timeout_msec));
  if (res != LIBUSB_SUCCESS) {
    return fromLibusb(res);
  }
  buf.resize(static_cast<size_t>(transferred));
  data = std::move(buf);
  return Error::NONE;
}

}  // namespace dcdc
