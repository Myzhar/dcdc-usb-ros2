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

#include <optional>

#include "dcdc_battery_logic.hpp"

using dcdc::tools::BatteryLogic;
using State = dcdc::tools::BatteryLogic::State;

namespace
{
// Shutdown below 12.3 V, recovery at 12.6 V, 10 sec to confirm, 30 sec countdown
BatteryLogic makeLogic() {return BatteryLogic(BatteryLogic::Config{12.3, 0.3, 10.0, 30.0});}

BatteryLogic makePending()
{
  auto logic = makeLogic();
  logic.update(0.0, 12.0);
  logic.update(10.0, 12.0);
  return logic;
}
}  // namespace

TEST(BatteryLogic, FullSequence)
{
  auto logic = makeLogic();
  EXPECT_EQ(logic.update(0.0, 12.3), State::NORMAL);
  EXPECT_EQ(logic.update(1.0, 12.2), State::LOW);
  EXPECT_FALSE(logic.timeToShutdown(1.0));
  EXPECT_EQ(logic.update(10.9, 12.2), State::LOW);
  EXPECT_EQ(logic.update(11.0, 12.2), State::PENDING);
  EXPECT_DOUBLE_EQ(*logic.timeToShutdown(21.0), 20.0);
  EXPECT_EQ(logic.update(40.9, 12.2), State::PENDING);
  EXPECT_EQ(logic.update(41.0, 12.2), State::SHUTTING_DOWN);
  EXPECT_EQ(logic.update(42.0, 16.0), State::SHUTTING_DOWN);
}

TEST(BatteryLogic, ShortDropIsIgnored)
{
  auto logic = makeLogic();
  logic.update(0.0, 9.0);
  EXPECT_EQ(logic.update(5.0, 12.4), State::NORMAL);
  EXPECT_EQ(logic.update(6.0, 9.0), State::LOW);
  EXPECT_EQ(logic.update(15.0, 9.0), State::LOW);  // The confirmation time restarted
}

TEST(BatteryLogic, CountdownStopsOnlyWithHysteresis)
{
  auto logic = makePending();
  ASSERT_EQ(logic.state(), State::PENDING);
  EXPECT_EQ(logic.update(12.0, 12.5), State::PENDING);
  EXPECT_EQ(logic.update(13.0, 12.7), State::NORMAL);
}

TEST(BatteryLogic, MissingVoltage)
{
  auto logic = makeLogic();
  EXPECT_EQ(logic.update(0.0, std::nullopt), State::NORMAL);
  EXPECT_EQ(logic.update(1000.0, std::nullopt), State::NORMAL);
  EXPECT_EQ(logic.update(1001.0, 12.0), State::LOW);
  EXPECT_EQ(logic.update(1012.0, std::nullopt), State::NORMAL);

  // The low battery is already confirmed: the countdown goes on
  logic = makePending();
  EXPECT_EQ(logic.update(20.0, std::nullopt), State::PENDING);
  EXPECT_EQ(logic.update(40.0, std::nullopt), State::SHUTTING_DOWN);
}

// 4S LiFePO4 battery, with the voltage steps measured by the converter (0.1558 V)
TEST(BatteryLogic, DefaultThresholds)
{
  auto logic = BatteryLogic(BatteryLogic::Config{});
  EXPECT_EQ(logic.update(0.0, 74 * 0.1558), State::NORMAL);    // 11.53 V
  EXPECT_EQ(logic.update(1.0, 73 * 0.1558), State::LOW);       // 11.37 V
  EXPECT_EQ(logic.update(11.0, 73 * 0.1558), State::PENDING);
  EXPECT_EQ(logic.update(12.0, 77 * 0.1558), State::PENDING);  // 12.00 V, motors stopped
  EXPECT_EQ(logic.update(13.0, 78 * 0.1558), State::NORMAL);   // 12.15 V
}
