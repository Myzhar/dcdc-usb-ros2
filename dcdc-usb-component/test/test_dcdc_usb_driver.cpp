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

#include <gtest/gtest.h>

#include <deque>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "dcdc_usb_driver.hpp"

using dcdc::DcdcUsbDriver;
using dcdc::Error;
namespace proto = dcdc::protocol;

namespace
{
const int TIMEOUT_MSEC = 50;

/// Simulated converter
class FakeTransport : public dcdc::UsbTransport
{
public:
  Error open() override
  {
    opened = true;
    return Error::NONE;
  }
  void close() override {opened = false;}
  bool isOpen() const override {return opened;}

  Error write(const std::vector<uint8_t> & data, int) override
  {
    written.push_back(data);
    if (mute) {
      return Error::NONE;
    }
    if (data[0] == 0x81) {
      std::vector<uint8_t> msg(24, 0);
      msg[0] = 0x82;
      msg[1] = 0x01;
      msg[2] = 7;
      msg[3] = 90;
      msg[4] = 80;
      msg[5] = 103;
      msg[6] = 0x08 | 0x10;
      msg[23] = (4 << 5) | 3;
      queue.push_back(msg);
    } else if (data[0] == 0xB1) {
      if (data[1] == 0x06 && ack_error == 0) {
        code = data[2];
      }
      queue.push_back({0xB2, ack_error, data[1], code});
    }
    return Error::NONE;
  }

  Error read(std::vector<uint8_t> & data, int) override
  {
    if (queue.empty()) {
      return Error::TIMEOUT;
    }
    data = queue.front();
    queue.pop_front();
    return Error::NONE;
  }

  bool opened = false;
  bool mute = false;
  uint8_t ack_error = 0;
  uint8_t code = 95;
  std::deque<std::vector<uint8_t>> queue;
  std::vector<std::vector<uint8_t>> written;
};

class DriverTest : public ::testing::Test
{
protected:
  DriverTest()
  {
    auto transport = std::make_unique<FakeTransport>();
    fake = transport.get();
    driver = std::make_unique<DcdcUsbDriver>(std::move(transport));
  }
  FakeTransport * fake;
  std::unique_ptr<DcdcUsbDriver> driver;
};
}  // namespace

TEST(Protocol, CodeToVoltage)
{
  // Limits of the regulator feedback network
  EXPECT_NEAR(proto::codeToVoltage(0), 26.146, 0.001);
  EXPECT_NEAR(proto::codeToVoltage(255), 4.272, 0.001);
  for (int code = 1; code <= 255; code++) {
    EXPECT_LT(proto::codeToVoltage(code), proto::codeToVoltage(code - 1));
  }
}

TEST(Protocol, VoltageToCodeNeverExceedsTheLimits)
{
  for (double v = 5.0; v <= 24.0; v += 0.01) {
    const auto code = proto::voltageToCode(v, 5.0, 24.0);
    ASSERT_TRUE(code) << v;
    const double applied = proto::codeToVoltage(*code);
    EXPECT_GE(applied, 5.0) << v;
    EXPECT_LE(applied, 24.0) << v;
    EXPECT_NEAR(applied, v, 0.55) << v;
  }
  const auto code = proto::voltageToCode(12.0, 11.4, 12.6);
  ASSERT_TRUE(code);
  EXPECT_NEAR(proto::codeToVoltage(*code), 12.0, 0.07);
}

TEST(Protocol, VoltageToCodeRejectsInvalidValues)
{
  EXPECT_FALSE(proto::voltageToCode(12.61, 11.4, 12.6));
  EXPECT_FALSE(proto::voltageToCode(11.39, 11.4, 12.6));
  EXPECT_FALSE(proto::voltageToCode(std::numeric_limits<double>::quiet_NaN(), 5.0, 24.0));
  EXPECT_FALSE(proto::voltageToCode(std::numeric_limits<double>::infinity(), 5.0, 24.0));
  // The limits of the converter are applied even if the configured ones are wider
  EXPECT_FALSE(proto::voltageToCode(25.0, 0.0, 100.0));
  EXPECT_FALSE(proto::voltageToCode(4.5, 0.0, 100.0));
}

TEST(Protocol, ParseStatusRejectsInvalidMessages)
{
  EXPECT_FALSE(proto::parseStatus({}));
  EXPECT_FALSE(proto::parseStatus({0x82, 0, 0}));
  EXPECT_FALSE(proto::parseStatus(std::vector<uint8_t>(24, 0)));
}

TEST_F(DriverTest, ReadStatus)
{
  ASSERT_EQ(driver->connect(TIMEOUT_MSEC), Error::NONE);
  proto::Status status;
  ASSERT_EQ(driver->readStatus(status), Error::NONE);
  EXPECT_EQ(status.mode, 1);
  EXPECT_EQ(status.state, 7);
  EXPECT_NEAR(status.input_voltage, 14.022, 1e-6);
  EXPECT_NEAR(status.ignition_voltage, 12.464, 1e-6);
  EXPECT_NEAR(status.output_voltage, 12.051, 1e-6);
  EXPECT_FALSE(status.power_switch);
  EXPECT_TRUE(status.output_enabled);
  EXPECT_TRUE(status.aux_enabled);
  EXPECT_EQ(status.version_major, 4);
  EXPECT_EQ(status.version_minor, 3);
}

TEST_F(DriverTest, SetVoltage)
{
  ASSERT_EQ(driver->connect(TIMEOUT_MSEC), Error::NONE);
  double applied = 0.0;
  ASSERT_EQ(driver->setVoltage(9.0, 5.0, 24.0, applied), Error::NONE);
  EXPECT_NEAR(applied, 9.0, 0.05);
  ASSERT_EQ(fake->written.size(), 1u);
  EXPECT_EQ(fake->written[0], (std::vector<uint8_t>{0xB1, 0x06, fake->code}));

  double setpoint = 0.0;
  ASSERT_EQ(driver->readSetpoint(setpoint), Error::NONE);
  EXPECT_DOUBLE_EQ(setpoint, applied);

  // The acknowledge of the command must not be used as status
  proto::Status status;
  EXPECT_EQ(driver->readStatus(status), Error::NONE);
}

TEST_F(DriverTest, SetVoltageOutOfRangeSendsNothing)
{
  ASSERT_EQ(driver->connect(TIMEOUT_MSEC), Error::NONE);
  double applied = 0.0;
  EXPECT_EQ(driver->setVoltage(19.0, 11.4, 12.6, applied), Error::OUT_OF_RANGE);
  EXPECT_TRUE(fake->written.empty());
}

TEST_F(DriverTest, SetVoltageRejectedByTheDevice)
{
  ASSERT_EQ(driver->connect(TIMEOUT_MSEC), Error::NONE);
  fake->ack_error = 1;
  double applied = 0.0;
  EXPECT_EQ(driver->setVoltage(12.0, 5.0, 24.0, applied), Error::REJECTED);
  EXPECT_DOUBLE_EQ(applied, 0.0);
}

TEST_F(DriverTest, SetSwitch)
{
  ASSERT_EQ(driver->connect(TIMEOUT_MSEC), Error::NONE);
  EXPECT_EQ(driver->setSwitch(dcdc::Switch::AUX_OUTPUT, true), Error::NONE);
  EXPECT_EQ(driver->setSwitch(dcdc::Switch::POWER_SWITCH, false), Error::NONE);
  EXPECT_EQ(driver->setSwitch(dcdc::Switch::MAIN_OUTPUT, true), Error::NONE);
  const std::vector<std::vector<uint8_t>> expected{
    {0xB1, 0x01, 1}, {0xB1, 0x02, 0}, {0xB1, 0x03, 1}};
  EXPECT_EQ(fake->written, expected);

  fake->ack_error = 0xFF;
  EXPECT_EQ(driver->setSwitch(dcdc::Switch::MAIN_OUTPUT, false), Error::REJECTED);
}

TEST_F(DriverTest, StaleMessagesAreDiscarded)
{
  fake->queue.push_back({0x82, 1, 2});
  ASSERT_EQ(driver->connect(TIMEOUT_MSEC), Error::NONE);
  EXPECT_TRUE(fake->queue.empty());

  fake->queue.push_back({0xB2, 0, 0x06, 10});
  proto::Status status;
  EXPECT_EQ(driver->readStatus(status), Error::NONE);

  fake->queue.push_back({0xB2, 0, 0x06, 10});
  double setpoint = 0.0;
  ASSERT_EQ(driver->readSetpoint(setpoint), Error::NONE);
  EXPECT_DOUBLE_EQ(setpoint, proto::codeToVoltage(fake->code));
}

TEST_F(DriverTest, NoReply)
{
  ASSERT_EQ(driver->connect(TIMEOUT_MSEC), Error::NONE);
  fake->mute = true;
  proto::Status status;
  EXPECT_EQ(driver->readStatus(status), Error::TIMEOUT);
}
