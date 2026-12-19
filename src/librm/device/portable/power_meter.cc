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

/**
 * @file  librm/device/portable/power_meter.cc
 * @brief IR 彩屏功率计（CAN 只读遥测）
 */

#include "power_meter.hpp"

namespace rm::device {
namespace {

/**
 * @brief 读取小端序 u16
 */
inline u16 LittleEndianU16(const u8 *data) {
  return static_cast<u16>(data[0] | (static_cast<u16>(data[1]) << 8));
}

/**
 * @brief 读取小端序 u32
 */
inline u32 LittleEndianU32(const u8 *data) {
  return static_cast<u32>(data[0]) | (static_cast<u32>(data[1]) << 8) | (static_cast<u32>(data[2]) << 16) |
         (static_cast<u32>(data[3]) << 24);
}

}  // namespace

PowerMeter::PowerMeter(hal::CanInterface &can, ClockMs clock) : CanDevice(can), clock_(clock) {}

/**
 * @return 母线电压(mV)
 */
u16 PowerMeter::voltage_mv() const { return static_cast<u16>(voltage_mv_.load()); }

/**
 * @return 电流(mA)，带符号
 */
i32 PowerMeter::current_ma() const { return this->current_ma_; }

/**
 * @return 瞬时功率(mW)，带符号
 */
i32 PowerMeter::power_mw() const { return this->power_mw_; }

/**
 * @return 本次上电累计能量(mWh)
 */
i32 PowerMeter::energy_mwh() const { return this->energy_mwh_; }

/**
 * @return 原始状态位
 */
u16 PowerMeter::status() const { return static_cast<u16>(status_.load()); }

/**
 * @return 传感器数据是否有效
 */
bool PowerMeter::sensor_ok() const { return (this->status_ & 0x0001u) != 0u; }

/**
 * @return 是否处于低压报警
 */
bool PowerMeter::low_voltage() const { return (this->status_ & 0x0002u) != 0u; }

/**
 * @return 是否处于过压报警
 */
bool PowerMeter::over_voltage() const { return (this->status_ & 0x0004u) != 0u; }

/**
 * @return 是否处于过流报警
 */
bool PowerMeter::over_current() const { return (this->status_ & 0x0008u) != 0u; }

/**
 * @brief CAN 回调，解析功率计周期上报的遥测帧
 * @param msg 收到的报文
 */
void PowerMeter::RxCallback(const hal::CanFrame *msg) {
  if (!msg || !clock_ || msg->dlc != hal::CanFrame::kDlc8 ||
      (msg->std_id != kIdTelemetry1 && msg->std_id != kIdTelemetry2)) {
    return;
  }
  // 中断不能等待被抢占的读者。争用时丢弃本帧，不刷新时间。
  if (busy_.test_and_set(std::memory_order_acquire)) return;
  const u64 now = clock_();
  if (msg->std_id == kIdTelemetry1) {
    voltage_mv_ = latest_.voltage_mv = LittleEndianU16(&msg->data[0]);
    current_ma_ = latest_.current_ma = static_cast<i32>(LittleEndianU32(&msg->data[2]));
    status_ = latest_.status = LittleEndianU16(&msg->data[6]);
    latest_.received1_ms = now;
    seen1_ = true;
  } else {
    power_mw_ = latest_.power_mw = static_cast<i32>(LittleEndianU32(&msg->data[0]));
    energy_mwh_ = latest_.energy_mwh = static_cast<i32>(LittleEndianU32(&msg->data[4]));
    latest_.received2_ms = now;
    seen2_ = true;
  }
  ++generation_;
  busy_.clear(std::memory_order_release);
}

PowerMeter::Snapshot PowerMeter::Poll() {
  if (!clock_ || busy_.test_and_set(std::memory_order_acquire)) return {};
  Snapshot out = latest_;
  const u32 generation = generation_;
  const bool first = seen1_;
  const bool second = seen2_;
  busy_.clear(std::memory_order_release);

  const u64 now = clock_();
  out.fresh1 = first && now - out.received1_ms < kTimeoutMs;
  out.fresh2 = second && now - out.received2_ms < kTimeoutMs;
  out.valid = out.fresh1 && out.fresh2 && (out.status & 1u);
  if (first || second) {
    Status state = out.valid && !(out.status & 0x000Eu) ? kOk : kFault;
    if (!out.fresh1 && !out.fresh2) state = kOffline;
    if (generation != reported_generation_ || state != reported_status_) {
      ReportStatus(state);
      reported_generation_ = generation;
      reported_status_ = state;
    }
  }
  return out;
}

}  // namespace rm::device
