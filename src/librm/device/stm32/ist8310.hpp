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
 * @file    librm/device/stm32/ist8310.hpp
 * @brief   IST8310磁力计
 */

#ifndef LIBRM_DEVICE_STM32_IST8310_HPP
#define LIBRM_DEVICE_STM32_IST8310_HPP

#include "librm/hal/stm32/hal.hpp"
#if defined(HAL_I2C_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)

#include "librm/typedefs.hpp"

namespace rm::device {

enum class IST8310Status : u8 {
  NO_ERROR = 0x00,
  NO_SENSOR = 0x40,
  SENSOR_ERROR = 0x80,
};

/**
 * @brief IST8310磁力计
 */
class IST8310 {
 public:
  IST8310(I2C_HandleTypeDef &hi2c, GPIO_TypeDef *rst_port, u16 rst_pin);
  IST8310() = delete;
  ~IST8310() = default;

  void Reset();
  void Update();
  [[nodiscard]] IST8310Status status() const;
  [[nodiscard]] f32 mag_x() const;
  [[nodiscard]] f32 mag_y() const;
  [[nodiscard]] f32 mag_z() const;

 private:
  void Write(u8 reg, u8 value);
  void Read(u8 reg, u8 *dst, usize size);

  I2C_HandleTypeDef *hi2c_;
  GPIO_TypeDef *rst_port_;
  u16 rst_pin_;
  IST8310Status status_{IST8310Status::NO_SENSOR};
  f32 mag_[3]{0};
};

}  // namespace rm::device

#endif  // HAL_I2C_MODULE_ENABLED && HAL_GPIO_MODULE_ENABLED

#endif  // LIBRM_DEVICE_STM32_IST8310_HPP