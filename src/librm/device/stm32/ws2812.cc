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
 * @file    librm/device/stm32/ws2812.cc
 * @brief   基于SPI模拟单线时序的WS2812 RGB LED驱动
 */

#include "librm/hal/stm32/hal.hpp"
#if defined(HAL_SPI_MODULE_ENABLED)

#include "ws2812.hpp"

namespace rm::device {

namespace {

constexpr u8 kWS2812LowLevel = 0xc0;
constexpr u8 kWS2812HighLevel = 0xf0;
constexpr u32 kSpiTimeoutMs = 0xffff;

}  // namespace

/**
 * @param hspi SPI外设句柄
 */
WS2812Led::WS2812Led(SPI_HandleTypeDef &hspi) : hspi_(&hspi) {}

/**
 * @brief 设置LED颜色并发送24位GRB帧（两次调用间隔大于50us即自动完成锁存复位）
 * @param r 红色分量 (0 ~ 255)
 * @param g 绿色分量 (0 ~ 255)
 * @param b 蓝色分量 (0 ~ 255)
 */
void WS2812Led::SetColor(u8 r, u8 g, u8 b) {
  u8 txbuf[24];
  u8 res = 0;
  for (int i = 0; i < 8; i++) {
    txbuf[7 - i] = (((g >> i) & 0x01) ? kWS2812HighLevel : kWS2812LowLevel) >> 1;
    txbuf[15 - i] = (((r >> i) & 0x01) ? kWS2812HighLevel : kWS2812LowLevel) >> 1;
    txbuf[23 - i] = (((b >> i) & 0x01) ? kWS2812HighLevel : kWS2812LowLevel) >> 1;
  }
  HAL_SPI_Transmit(hspi_, &res, 0, kSpiTimeoutMs);
  while (hspi_->State != HAL_SPI_STATE_READY) {
  }
  HAL_SPI_Transmit(hspi_, txbuf, sizeof(txbuf), kSpiTimeoutMs);
}

}  // namespace rm::device

#endif  // HAL_SPI_MODULE_ENABLED
