/*
  Copyright (c) 2026 XDU-IRobot

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice and this permission notice shall be included in all
  copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
  SOFTWARE.
*/

#include <array>
#include <cstring>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "librm.hpp"

using namespace rm;
using namespace rm::device;

namespace {

struct RecordedCanFrame {
  u16 id{};
  std::array<u8, 8> data{};
  usize size{};
};

class MockCan : public hal::CanInterface {
 public:
  void Write(u16 id, const u8 *data, usize size) override {
    RecordedCanFrame frame;
    frame.id = id;
    frame.size = size;
    if (data != nullptr && size <= frame.data.size()) {
      std::memcpy(frame.data.data(), data, size);
    }
    sent_frames.push_back(frame);
  }

  void Write(const hal::CanFrame &frame) override { Write(frame.std_id, frame.data.data(), frame.dlc); }
  void SetFilter(u16, u16) override {}
  void Begin() override {}
  void Stop() override {}

  void ClearFrames() { sent_frames.clear(); }

  std::vector<RecordedCanFrame> sent_frames;
};

const RecordedCanFrame *FindFrameById(const std::vector<RecordedCanFrame> &frames, u16 id) {
  for (const auto &frame : frames) {
    if (frame.id == id) {
      return &frame;
    }
  }
  return nullptr;
}

i16 ReadBigEndianI16(const std::array<u8, 8> &data, usize offset) {
  const u16 raw = (static_cast<u16>(data[offset]) << 8) | static_cast<u16>(data[offset + 1]);
  return static_cast<i16>(raw);
}

// DjiMotorBase::tx_buf_ holds raw CanInterface* pointers with fixed capacity 5,
// so keep mock buses alive for the entire test process.
MockCan g_can_all;
MockCan g_can_single;
MockCan g_can_mixed;

}  // namespace

TEST(DjiMotorTest, SendCommandClearsGm6020CurrentDirtyFlags) {
  g_can_all.ClearFrames();

  GM6020Current motor_low(g_can_all, 1);
  GM6020Current motor_high(g_can_all, 5);
  motor_low.SetCurrent(1000);
  motor_high.SetCurrent(-2000);

  DjiMotorBase::SendCommand();
  ASSERT_EQ(g_can_all.sent_frames.size(), 2u);

  const auto *frame_1fe = FindFrameById(g_can_all.sent_frames, 0x1fe);
  const auto *frame_2fe = FindFrameById(g_can_all.sent_frames, 0x2fe);
  ASSERT_NE(frame_1fe, nullptr);
  ASSERT_NE(frame_2fe, nullptr);
  EXPECT_EQ(frame_1fe->size, 8u);
  EXPECT_EQ(frame_2fe->size, 8u);
  EXPECT_EQ(ReadBigEndianI16(frame_1fe->data, 0), 1000);
  EXPECT_EQ(ReadBigEndianI16(frame_2fe->data, 0), -2000);

  // Without new SetCurrent calls, SendCommand must not resend 0x1fe or 0x2fe.
  g_can_all.ClearFrames();
  DjiMotorBase::SendCommand();
  EXPECT_TRUE(g_can_all.sent_frames.empty());
}

TEST(DjiMotorTest, SendCommandSingleCanClearsGm6020CurrentDirtyFlags) {
  g_can_single.ClearFrames();

  GM6020Current motor_low(g_can_single, 2);
  GM6020Current motor_high(g_can_single, 7);
  motor_low.SetCurrent(3000);
  motor_high.SetCurrent(-4000);

  DjiMotorBase::SendCommand(g_can_single);
  ASSERT_EQ(g_can_single.sent_frames.size(), 2u);

  const auto *frame_1fe = FindFrameById(g_can_single.sent_frames, 0x1fe);
  const auto *frame_2fe = FindFrameById(g_can_single.sent_frames, 0x2fe);
  ASSERT_NE(frame_1fe, nullptr);
  ASSERT_NE(frame_2fe, nullptr);
  EXPECT_EQ(ReadBigEndianI16(frame_1fe->data, 2), 3000);
  EXPECT_EQ(ReadBigEndianI16(frame_2fe->data, 4), -4000);

  // Without new SetCurrent calls, SendCommand(can) must not resend 0x1fe or 0x2fe.
  g_can_single.ClearFrames();
  DjiMotorBase::SendCommand(g_can_single);
  EXPECT_TRUE(g_can_single.sent_frames.empty());
}

TEST(DjiMotorTest, UpdatingOtherMotorDoesNotResendStaleGm6020CurrentFrame) {
  g_can_mixed.ClearFrames();

  GM6020Current gimbal_motor(g_can_mixed, 1);
  M3508 chassis_motor(g_can_mixed, 1);

  gimbal_motor.SetCurrent(5000);
  DjiMotorBase::SendCommand(g_can_mixed);
  ASSERT_EQ(g_can_mixed.sent_frames.size(), 1u);
  EXPECT_EQ(g_can_mixed.sent_frames[0].id, 0x1fe);

  // Only update M3508 on the same bus; stale 0x1fe frame must not be transmitted again.
  g_can_mixed.ClearFrames();
  chassis_motor.SetCurrent(1200);
  DjiMotorBase::SendCommand(g_can_mixed);
  ASSERT_EQ(g_can_mixed.sent_frames.size(), 1u);
  EXPECT_EQ(g_can_mixed.sent_frames[0].id, 0x200);
  EXPECT_EQ(ReadBigEndianI16(g_can_mixed.sent_frames[0].data, 0), 1200);
}

TEST(DjiMotorTest, Gm6020CurrentRejectsInvalidMotorId) {
  EXPECT_THROW((GM6020Current(g_can_mixed, 0)), std::runtime_error);
  EXPECT_THROW((GM6020Current(g_can_mixed, 8)), std::runtime_error);
  EXPECT_NO_THROW((GM6020Current(g_can_mixed, 1)));
  EXPECT_NO_THROW((GM6020Current(g_can_mixed, 7)));
}
