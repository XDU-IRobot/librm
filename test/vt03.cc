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

#include <gtest/gtest.h>

#include "librm.hpp"

using namespace rm;
using namespace rm::device;

namespace {

constexpr float kFloatEpsilon = 1e-4f;

struct __attribute__((__packed__)) RawVt03Frame {
  u8 sof_1;
  u8 sof_2;
  u64 ch_0 : 11;
  u64 ch_1 : 11;
  u64 ch_2 : 11;
  u64 ch_3 : 11;
  u64 mode_sw : 2;
  u64 pause : 1;
  u64 fn_1 : 1;
  u64 fn_2 : 1;
  u64 wheel : 11;
  u64 trigger : 1;
  i16 mouse_x;
  i16 mouse_y;
  i16 mouse_z;
  u8 mouse_left : 2;
  u8 mouse_right : 2;
  u8 mouse_middle : 2;
  u16 key;
  u16 crc16;
};

static_assert(sizeof(RawVt03Frame) == 21, "VT03 frame must be 21 bytes");

std::array<u8, 21> BuildVt03Frame(const RawVt03Frame &input) {
  RawVt03Frame frame = input;
  frame.sof_1 = 0xa9;
  frame.sof_2 = 0x53;

  std::array<u8, 21> bytes{};
  std::memcpy(bytes.data(), &frame, bytes.size());

  const u16 crc = modules::Crc16(bytes.data(), bytes.size() - 2, modules::CRC16_INIT);
  bytes[19] = static_cast<u8>(crc & 0xff);
  bytes[20] = static_cast<u8>((crc >> 8) & 0xff);
  return bytes;
}

void FeedBytes(VT03 &vt03, const std::array<u8, 21> &frame) {
  for (u8 byte : frame) {
    vt03 << byte;
  }
}

RawVt03Frame MakeSampleFrame(u16 ch0, u16 ch1, u16 ch2, u16 ch3, u8 mode_sw, u16 wheel, u16 key) {
  RawVt03Frame frame{};
  frame.ch_0 = ch0;
  frame.ch_1 = ch1;
  frame.ch_2 = ch2;
  frame.ch_3 = ch3;
  frame.mode_sw = mode_sw;
  frame.pause = 1;
  frame.fn_1 = 0;
  frame.fn_2 = 1;
  frame.wheel = wheel;
  frame.trigger = 1;
  frame.mouse_x = -120;
  frame.mouse_y = 340;
  frame.mouse_z = -5;
  frame.mouse_left = 1;
  frame.mouse_right = 0;
  frame.mouse_middle = 1;
  frame.key = key;
  return frame;
}

}  // namespace

TEST(VT03Test, SingleFrameParsedImmediately) {
  VT03 vt03;
  const auto frame = BuildVt03Frame(MakeSampleFrame(1684, 364, 1024, 1684, 2, 364, VT03::kW | VT03::kShift));

  FeedBytes(vt03, frame);

  EXPECT_EQ(vt03.online_status(), Device::kOk);
  EXPECT_NEAR(vt03.data().right_x, 1.0f, kFloatEpsilon);
  EXPECT_NEAR(vt03.data().right_y, -1.0f, kFloatEpsilon);
  EXPECT_NEAR(vt03.data().left_y, 0.0f, kFloatEpsilon);
  EXPECT_NEAR(vt03.data().left_x, 1.0f, kFloatEpsilon);
  EXPECT_EQ(vt03.data().switch_position, VT03::SwitchPosition::S);
  EXPECT_TRUE(vt03.data().pause_button);
  EXPECT_FALSE(vt03.data().left_button);
  EXPECT_TRUE(vt03.data().right_button);
  EXPECT_NEAR(vt03.data().dial, -1.0f, kFloatEpsilon);
  EXPECT_TRUE(vt03.data().trigger);
  EXPECT_EQ(vt03.data().mouse_x, -120);
  EXPECT_EQ(vt03.data().mouse_y, 340);
  EXPECT_EQ(vt03.data().mouse_z, -5);
  EXPECT_TRUE(vt03.data().mouse_button_left);
  EXPECT_FALSE(vt03.data().mouse_button_right);
  EXPECT_TRUE(vt03.data().mouse_button_middle);
  EXPECT_EQ(vt03.data().keyboard_key, VT03::kW | VT03::kShift);
}

TEST(VT03Test, ConsecutiveFramesNotDropped) {
  VT03 vt03;
  const auto frame1 = BuildVt03Frame(MakeSampleFrame(1684, 1024, 1024, 1024, 0, 1024, VT03::kW));
  const auto frame2 = BuildVt03Frame(MakeSampleFrame(364, 1684, 364, 364, 1, 1684, VT03::kD));

  FeedBytes(vt03, frame1);
  EXPECT_NEAR(vt03.data().right_x, 1.0f, kFloatEpsilon);
  EXPECT_EQ(vt03.data().keyboard_key, VT03::kW);

  FeedBytes(vt03, frame2);
  EXPECT_NEAR(vt03.data().right_x, -1.0f, kFloatEpsilon);
  EXPECT_NEAR(vt03.data().right_y, 1.0f, kFloatEpsilon);
  EXPECT_NEAR(vt03.data().left_y, -1.0f, kFloatEpsilon);
  EXPECT_NEAR(vt03.data().left_x, -1.0f, kFloatEpsilon);
  EXPECT_EQ(vt03.data().switch_position, VT03::SwitchPosition::N);
  EXPECT_NEAR(vt03.data().dial, 1.0f, kFloatEpsilon);
  EXPECT_EQ(vt03.data().keyboard_key, VT03::kD);
}

TEST(VT03Test, RecoversAfterInvalidSof1) {
  VT03 vt03;
  const auto frame = BuildVt03Frame(MakeSampleFrame(1684, 1024, 1024, 1024, 2, 1024, VT03::kR));

  // Leading 0xa9 followed by non-0x53 byte must reset FSM back to kSof0
  vt03 << 0xa9;
  vt03 << 0x00;

  FeedBytes(vt03, frame);

  EXPECT_EQ(vt03.online_status(), Device::kOk);
  EXPECT_NEAR(vt03.data().right_x, 1.0f, kFloatEpsilon);
  EXPECT_EQ(vt03.data().keyboard_key, VT03::kR);
}

TEST(VT03Test, RecoversAfterRepeatedSof0) {
  VT03 vt03;
  const auto frame = BuildVt03Frame(MakeSampleFrame(364, 1024, 1024, 1024, 1, 1024, VT03::kE));

  // A stray 0xa9 immediately before a valid frame (0xa9 0x53 ...) must not consume the valid SOF0
  vt03 << 0xa9;

  FeedBytes(vt03, frame);

  EXPECT_EQ(vt03.online_status(), Device::kOk);
  EXPECT_NEAR(vt03.data().right_x, -1.0f, kFloatEpsilon);
  EXPECT_EQ(vt03.data().keyboard_key, VT03::kE);
}

TEST(VT03Test, InvalidCrcDroppedWithoutBreakingNextFrame) {
  VT03 vt03;
  auto bad_frame = BuildVt03Frame(MakeSampleFrame(1684, 1024, 1024, 1024, 2, 1024, VT03::kQ));
  bad_frame[20] ^= 0xff;
  const auto good_frame = BuildVt03Frame(MakeSampleFrame(364, 1024, 1024, 1024, 1, 1024, VT03::kF));

  FeedBytes(vt03, bad_frame);
  EXPECT_EQ(vt03.data().keyboard_key, 0);

  FeedBytes(vt03, good_frame);
  EXPECT_EQ(vt03.online_status(), Device::kOk);
  EXPECT_NEAR(vt03.data().right_x, -1.0f, kFloatEpsilon);
  EXPECT_EQ(vt03.data().keyboard_key, VT03::kF);
}
