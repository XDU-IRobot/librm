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
 * @file    librm/device/stm32/ist8310.cc
 * @brief   IST8310磁力计
 */

#include <chrono>

#include "librm/hal/stm32/hal.hpp"
#if defined(HAL_I2C_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)

#include "ist8310.hpp"

#include "librm/time.hpp"

namespace rm::device {

namespace {

using namespace std::chrono_literals;

constexpr u8 IST8310_I2C_ADDRESS = 0x0E;
constexpr u8 IST8310_WHO_AM_I = 0x00;        // ist8310 "who am I"
constexpr u8 IST8310_WHO_AM_I_VALUE = 0x10;  // device ID

constexpr auto IST8310_COMM_WAIT_TIME_SHORT = 150us;
constexpr auto IST8310_COMM_WAIT_TIME_LONG = 50ms;

constexpr u8 IST8310_DATA_READY_BIT = 2;

constexpr u8 IST8310_DATA_OUT_X_L = 0x03;

constexpr f32 IST8310_SENSITIVITY = 0.3f;  // 原始数据到单位ut的换算系数

constexpr u32 kWriteTimeoutMs = 10;
constexpr u32 kReadTimeoutMs = 1000;

/// 初始化操作：寄存器地址、写入值
struct InitOp {
  u8 reg;
  u8 value;
};

/// 初始化序列
constexpr InitOp kInitSequence[] = {
    {0x0B, 0x08},  // 开启中断，并且设置低电平
    {0x41, 0x09},  // 平均采样两次
    {0x42, 0xC0},  // 必须是0xC0
    {0x0A, 0x0B},  // 200Hz输出频率
};

}  // namespace

/**
 * @param hi2c I2C外设句柄
 */
IST8310::IST8310(I2C_HandleTypeDef &hi2c, GPIO_TypeDef *rst_port, u16 rst_pin)
    : hi2c_(&hi2c), rst_port_(rst_port), rst_pin_(rst_pin) {
  // 开机复位
  this->Reset();

  u8 buf = 0;

  // 检查"who am i"寄存器的值是否正确
  this->Read(IST8310_WHO_AM_I, &buf, 1);
  if (buf != IST8310_WHO_AM_I_VALUE) {
    this->status_ = IST8310Status::NO_SENSOR;
  }

  // 发送初始化序列，有错误则设置status为对应错误码
  for (const auto &operation : kInitSequence) {
    this->Write(operation.reg, operation.value);
    Sleep(IST8310_COMM_WAIT_TIME_SHORT);
    this->Read(operation.reg, &buf, 1);
    Sleep(IST8310_COMM_WAIT_TIME_SHORT);
    if (buf != operation.value) {
      this->status_ = IST8310Status::SENSOR_ERROR;
    }
  }
  this->status_ = IST8310Status::NO_ERROR;
}

/**
 * @brief 写一个寄存器
 * @param reg   寄存器地址
 * @param value 待写入的值
 */
void IST8310::Write(u8 reg, u8 value) {
  HAL_I2C_Mem_Write(hi2c_, IST8310_I2C_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, kWriteTimeoutMs);
}

/**
 * @brief 从寄存器连续读取数据
 * @param reg  起始寄存器地址
 * @param dst  接收缓冲区
 * @param size 读取长度
 */
void IST8310::Read(u8 reg, u8 *dst, usize size) {
  HAL_I2C_Mem_Read(hi2c_, IST8310_I2C_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT, dst, static_cast<uint16_t>(size),
                   kReadTimeoutMs);
}

/**
 * @brief 重置传感器
 */
void IST8310::Reset() {
  HAL_GPIO_WritePin(this->rst_port_, this->rst_pin_, GPIO_PIN_RESET);
  Sleep(IST8310_COMM_WAIT_TIME_LONG);
  HAL_GPIO_WritePin(this->rst_port_, this->rst_pin_, GPIO_PIN_SET);
  Sleep(IST8310_COMM_WAIT_TIME_LONG);
}

/**
 * @brief 更新传感器数据
 */
void IST8310::Update() {
  u8 buf[6]{};
  this->Read(IST8310_DATA_OUT_X_L, buf, sizeof(buf));
  this->mag_[0] = static_cast<f32>(static_cast<i16>(buf[1] << 8 | buf[0])) * IST8310_SENSITIVITY;
  this->mag_[1] = static_cast<f32>(static_cast<i16>(buf[3] << 8 | buf[2])) * IST8310_SENSITIVITY;
  this->mag_[2] = static_cast<f32>(static_cast<i16>(buf[5] << 8 | buf[4])) * IST8310_SENSITIVITY;
}

/**
 * @return 传感器状态
 */
IST8310Status IST8310::status() const { return this->status_; }

/**
 * @return 磁力计X轴数据(uT)
 */
f32 IST8310::mag_x() const { return this->mag_[0]; }

/**
 * @return 磁力计Y轴数据(uT)
 */
f32 IST8310::mag_y() const { return this->mag_[1]; }

/**
 * @return 磁力计Z轴数据(uT)
 */
f32 IST8310::mag_z() const { return this->mag_[2]; }

}  // namespace rm::device

#endif  // HAL_I2C_MODULE_ENABLED && HAL_GPIO_MODULE_ENABLED
