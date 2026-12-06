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
 * @file    librm/device/stm32/ws2812.hpp
 * @brief   基于SPI模拟单线时序的WS2812 RGB LED驱动
 */

#ifndef LIBRM_DEVICE_STM32_WS2812_HPP
#define LIBRM_DEVICE_STM32_WS2812_HPP

#include "librm/hal/stm32/hal.hpp"
#if defined(HAL_SPI_MODULE_ENABLED)

#include "librm/typedefs.hpp"

namespace rm::device {

/**
 * @brief 基于SPI模拟单线时序的WS2812 RGB LED驱动（单颗）
 *
 * 每个SPI字节对应WS2812的一位：0码发送0x60（0b01100000，2个高电平bit+6个低电平bit），
 * 1码发送0x78（0b01111000，4个高电平bit+4个低电平bit），首尾bit均为0使MOSI在字节边界保持低电平。
 *
 * CubeMX SPI配置说明：
 * - Mode: Transmit Only Master（仅需将MOSI接到WS2812的DIN引脚，SCK无需引出）
 * - Data Size: 8 Bits, First Bit: MSB First
 * - Baud Rate: 调整SPI时钟源与Prescaler，使波特率落在 5.5 ~ 6.5 MBit/s（推荐 6.0 MBit/s，此时 1 字节周期为 1.33us，
 *   0码高电平约 333ns、1码高电平约 667ns，满足WS2812时序要求）
 * - CPOL = Low, CPHA = 2 Edge（使MOSI空闲保持低电平，避免复位期间误触发）
 */
class WS2812Led {
 public:
  WS2812Led() = delete;
  ~WS2812Led() = default;
  explicit WS2812Led(SPI_HandleTypeDef &hspi);

  WS2812Led(const WS2812Led &) = delete;
  WS2812Led &operator=(const WS2812Led &) = delete;

  void SetColor(u8 r, u8 g, u8 b);

 private:
  SPI_HandleTypeDef *hspi_;
};

}  // namespace rm::device

#endif  // HAL_SPI_MODULE_ENABLED

#endif  // LIBRM_DEVICE_STM32_WS2812_HPP
