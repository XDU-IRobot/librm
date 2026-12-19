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
 * @file  librm/device/portable/power_meter.hpp
 * @brief IR 彩屏功率计（CAN 只读遥测）
 *
 * @note 总线为经典 CAN 2.0A，500 kbit/s，功率计每 100 ms 周期发送两帧，小端序。
 * @note 0x300：电压(mV, u16) | 电流(mA, i32) | 状态位(u16)
 * @note 0x301：功率(mW, i32) | 本次上电累计能量(mWh, i32)
 * @note 状态位：bit0 传感器有效，bit1 低压，bit2 过压，bit3 过流，
 *       bit4 Bus-Off，bit5 屏幕翻转，bit6 蜂鸣器开启，bit7 晶振故障。
 * @note 本驱动只读，不发送 0x310 控制帧。
 */

#ifndef LIBRM_DEVICE_PORTABLE_POWER_METER_HPP
#define LIBRM_DEVICE_PORTABLE_POWER_METER_HPP

#include <atomic>
#include "librm/typedefs.hpp"
#include "librm/device/portable/can_device.hpp"

namespace rm::device {

/**
 * @brief IR 彩屏功率计
 */
class PowerMeter final : public CanDevice {
 public:
  constexpr static u16 kIdTelemetry1 = 0x300;  ///< 电压、电流、状态
  constexpr static u16 kIdTelemetry2 = 0x301;  ///< 功率、累计能量

  using ClockMs = u64 (*)();  ///< 单调毫秒时钟，必须可在接收回调中使用
  static constexpr u32 kTimeoutMs = 300;

  struct Snapshot {
    u16 voltage_mv{};
    i32 current_ma{};
    u16 status{};
    i32 power_mw{};
    i32 energy_mwh{};
    u64 received1_ms{}, received2_ms{};
    bool fresh1{}, fresh2{};
    bool valid{};  ///< 两帧新鲜且传感器有效，报警另查 status
  };

  PowerMeter(hal::CanInterface &can, ClockMs clock);
  PowerMeter(const PowerMeter &) = delete;
  PowerMeter &operator=(const PowerMeter &) = delete;
  ~PowerMeter() override = default;

  // 在设备管理任务中周期调用。争用时返回空快照，下次循环重试。
  [[nodiscard]] Snapshot Poll();
  // 以下单项接口仅用于诊断，可能返回旧值。
  [[nodiscard]] u16 voltage_mv() const;    ///< 母线电压(mV)
  [[nodiscard]] i32 current_ma() const;    ///< 电流(mA)，带符号
  [[nodiscard]] i32 power_mw() const;      ///< 瞬时功率(mW)，带符号
  [[nodiscard]] i32 energy_mwh() const;    ///< 本次上电累计能量(mWh)
  [[nodiscard]] u16 status() const;        ///< 原始状态位

  [[nodiscard]] bool sensor_ok() const;     ///< 传感器数据有效
  [[nodiscard]] bool low_voltage() const;   ///< 低压报警
  [[nodiscard]] bool over_voltage() const;  ///< 过压报警
  [[nodiscard]] bool over_current() const;  ///< 过流报警

  void RxCallback(const hal::CanFrame *msg) override;

 private:
  static_assert(std::atomic<u32>::is_always_lock_free, "Requires lock-free 32-bit atomics");
  ClockMs clock_;
  std::atomic_flag busy_ = ATOMIC_FLAG_INIT;
  Snapshot latest_{};
  u32 generation_{}, reported_generation_{};
  Status reported_status_{kUnknown};
  bool seen1_{}, seen2_{};
  // 诊断接口独立读取，不保证跨字段一致性。
  std::atomic<u32> voltage_mv_{}, status_{};
  std::atomic<i32> current_ma_{}, power_mw_{}, energy_mwh_{};
};

}  // namespace rm::device

#endif  // LIBRM_DEVICE_PORTABLE_POWER_METER_HPP
