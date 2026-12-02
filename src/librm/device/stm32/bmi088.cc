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
 * @file    librm/device/stm32/bmi088.cc
 * @brief   BMI088 IMU
 * @todo    DMA传输+硬件片选(maybe)
 */

#include <chrono>

#include "librm/hal/stm32/hal.hpp"
#if defined(HAL_SPI_MODULE_ENABLED) && defined(HAL_GPIO_MODULE_ENABLED)

#include "bmi088.hpp"

#include "librm/time.hpp"

namespace rm::device {

namespace {

using namespace std::chrono_literals;

constexpr f32 BMI088_TEMP_FACTOR = 0.125f;
constexpr f32 BMI088_TEMP_OFFSET = 23.0f;

constexpr usize BMI088_WRITE_ACCEL_REG_NUM = 6;
constexpr usize BMI088_WRITE_GYRO_REG_NUM = 6;

constexpr usize BMI088_GYRO_DATA_READY_BIT = 0;
constexpr usize BMI088_ACCEL_DATA_READY_BIT = 1;
constexpr usize BMI088_ACCEL_TEMP_DATA_READY_BIT = 2;

constexpr auto BMI088_LONG_DELAY_TIME = 80ms;
constexpr auto BMI088_COM_WAIT_SENSOR_TIME = 1ms;

constexpr u16 BMI088_ACCEL_IIC_ADDRESS = (0x18 << 1);
constexpr u16 BMI088_GYRO_IIC_ADDRESS = (0x68 << 1);

#define BMI088_ACCEL_RANGE_3G
// #define BMI088_ACCEL_RANGE_6G
// #define BMI088_ACCEL_RANGE_12G
// #define BMI088_ACCEL_RANGE_24G

#define BMI088_GYRO_RANGE_2000
// #define BMI088_GYRO_RANGE_1000
// #define BMI088_GYRO_RANGE_500
// #define BMI088_GYRO_RANGE_250
// #define BMI088_GYRO_RANGE_125

constexpr f32 BMI088_ACCEL_3G_SEN = 0.0008974358974f;
constexpr f32 BMI088_ACCEL_6G_SEN = 0.00179443359375f;
constexpr f32 BMI088_ACCEL_12G_SEN = 0.0035888671875f;
constexpr f32 BMI088_ACCEL_24G_SEN = 0.007177734375f;

constexpr f32 BMI088_ACCEL_SENSITIVITY[4] = {BMI088_ACCEL_3G_SEN, BMI088_ACCEL_6G_SEN, BMI088_ACCEL_12G_SEN,
                                             BMI088_ACCEL_24G_SEN};

constexpr f32 BMI088_GYRO_2000_SEN = 0.00106526443603169529841533860381f;
constexpr f32 BMI088_GYRO_1000_SEN = 0.00053263221801584764920766930190693f;
constexpr f32 BMI088_GYRO_500_SEN = 0.00026631610900792382460383465095346f;
constexpr f32 BMI088_GYRO_250_SEN = 0.00013315805450396191230191732547673f;
constexpr f32 BMI088_GYRO_125_SEN = 0.000066579027251980956150958662738366f;

constexpr f32 BMI088_GYRO_SENSITIVITY[5] = {BMI088_GYRO_2000_SEN, BMI088_GYRO_1000_SEN, BMI088_GYRO_500_SEN,
                                            BMI088_GYRO_250_SEN, BMI088_GYRO_125_SEN};
/******************
 * REGISTERS
 ******************/

constexpr u8 BMI088_ACC_CHIP_ID = 0x00;  // who am i
constexpr u8 BMI088_ACC_CHIP_ID_VALUE = 0x1E;

constexpr u8 BMI088_ACC_ERR_REG = 0x02;
constexpr u8 BMI088_ACCEL_CONFIG_ERROR_SHIFTS = 0x2;
constexpr u8 BMI088_ACCEL_CONFIG_ERROR = (1 << BMI088_ACCEL_CONFIG_ERROR_SHIFTS);
constexpr u8 BMI088_FATAL_ERROR_SHIFTS = 0x0;

constexpr u8 BMI088_ACC_STATUS = 0x03;
constexpr u8 BMI088_ACCEL_DRDY_SHIFTS = 0x7;
constexpr u8 BMI088_ACCEL_DRDY = (1 << BMI088_ACCEL_DRDY_SHIFTS);

constexpr u8 BMI088_ACCEL_XOUT_L = 0x12;
constexpr u8 BMI088_ACCEL_XOUT_M = 0x13;
constexpr u8 BMI088_ACCEL_YOUT_L = 0x14;
constexpr u8 BMI088_ACCEL_YOUT_M = 0x15;
constexpr u8 BMI088_ACCEL_ZOUT_L = 0x16;
constexpr u8 BMI088_ACCEL_ZOUT_M = 0x17;

constexpr u8 BMI088_SENSORTIME_DATA_L = 0x18;
constexpr u8 BMI088_SENSORTIME_DATA_M = 0x19;
constexpr u8 BMI088_SENSORTIME_DATA_HPP = 0x1A;

constexpr u8 BMI088_ACC_INT_STAT_1 = 0x1D;
constexpr u8 BMI088_ACCEL_DRDY_INTERRUPT_SHFITS = 0x7;
constexpr u8 BMI088_ACCEL_DRDY_INTERRUPT = (1 << BMI088_ACCEL_DRDY_INTERRUPT_SHFITS);

constexpr u8 BMI088_TEMP_M = 0x22;

constexpr u8 BMI088_TEMP_L = 0x23;

constexpr u8 BMI088_ACC_CONF = 0x40;
constexpr u8 BMI088_ACC_CONF_MUST_Set = 0x80;
constexpr u8 BMI088_ACC_BWP_SHFITS = 0x4;
constexpr u8 BMI088_ACC_OSR4 = (0x0 << BMI088_ACC_BWP_SHFITS);
constexpr u8 BMI088_ACC_OSR2 = (0x1 << BMI088_ACC_BWP_SHFITS);
constexpr u8 BMI088_ACC_NORMAL = (0x2 << BMI088_ACC_BWP_SHFITS);

constexpr u8 BMI088_ACC_ODR_SHFITS = 0x0;
constexpr u8 BMI088_ACC_12_5_HZ = (0x5 << BMI088_ACC_ODR_SHFITS);
constexpr u8 BMI088_ACC_25_HZ = (0x6 << BMI088_ACC_ODR_SHFITS);
constexpr u8 BMI088_ACC_50_HZ = (0x7 << BMI088_ACC_ODR_SHFITS);
constexpr u8 BMI088_ACC_100_HZ = (0x8 << BMI088_ACC_ODR_SHFITS);
constexpr u8 BMI088_ACC_200_HZ = (0x9 << BMI088_ACC_ODR_SHFITS);
constexpr u8 BMI088_ACC_400_HZ = (0xA << BMI088_ACC_ODR_SHFITS);
constexpr u8 BMI088_ACC_800_HZ = (0xB << BMI088_ACC_ODR_SHFITS);
constexpr u8 BMI088_ACC_1600_HZ = (0xC << BMI088_ACC_ODR_SHFITS);

constexpr u8 BMI088_ACC_RANGE = 0x41;

constexpr u8 BMI088_ACC_RANGE_SHFITS = 0x0;
constexpr u8 BMI088_ACC_RANGE_3G = (0x0 << BMI088_ACC_RANGE_SHFITS);
constexpr u8 BMI088_ACC_RANGE_6G = (0x1 << BMI088_ACC_RANGE_SHFITS);
constexpr u8 BMI088_ACC_RANGE_12G = (0x2 << BMI088_ACC_RANGE_SHFITS);
constexpr u8 BMI088_ACC_RANGE_24G = (0x3 << BMI088_ACC_RANGE_SHFITS);

constexpr u8 BMI088_INT1_IO_CTRL = 0x53;
constexpr u8 BMI088_ACC_INT1_IO_ENABLE_SHFITS = 0x3;
constexpr u8 BMI088_ACC_INT1_IO_ENABLE = (0x1 << BMI088_ACC_INT1_IO_ENABLE_SHFITS);
constexpr u8 BMI088_ACC_INT1_GPIO_MODE_SHFITS = 0x2;
constexpr u8 BMI088_ACC_INT1_GPIO_PP = (0x0 << BMI088_ACC_INT1_GPIO_MODE_SHFITS);
constexpr u8 BMI088_ACC_INT1_GPIO_OD = (0x1 << BMI088_ACC_INT1_GPIO_MODE_SHFITS);
constexpr u8 BMI088_ACC_INT1_GPIO_LVL_SHFITS = 0x1;
constexpr u8 BMI088_ACC_INT1_GPIO_LOW = (0x0 << BMI088_ACC_INT1_GPIO_LVL_SHFITS);
constexpr u8 BMI088_ACC_INT1_GPIO_HIGH = (0x1 << BMI088_ACC_INT1_GPIO_LVL_SHFITS);

constexpr u8 BMI088_INT2_IO_CTRL = 0x54;
constexpr u8 BMI088_ACC_INT2_IO_ENABLE_SHFITS = 0x3;
constexpr u8 BMI088_ACC_INT2_IO_ENABLE = (0x1 << BMI088_ACC_INT2_IO_ENABLE_SHFITS);
constexpr u8 BMI088_ACC_INT2_GPIO_MODE_SHFITS = 0x2;
constexpr u8 BMI088_ACC_INT2_GPIO_PP = (0x0 << BMI088_ACC_INT2_GPIO_MODE_SHFITS);
constexpr u8 BMI088_ACC_INT2_GPIO_OD = (0x1 << BMI088_ACC_INT2_GPIO_MODE_SHFITS);
constexpr u8 BMI088_ACC_INT2_GPIO_LVL_SHFITS = 0x1;
constexpr u8 BMI088_ACC_INT2_GPIO_LOW = (0x0 << BMI088_ACC_INT2_GPIO_LVL_SHFITS);
constexpr u8 BMI088_ACC_INT2_GPIO_HIGH = (0x1 << BMI088_ACC_INT2_GPIO_LVL_SHFITS);

constexpr u8 BMI088_INT_MAP_DATA = 0x58;
constexpr u8 BMI088_ACC_INT2_DRDY_INTERRUPT_SHFITS = 0x6;
constexpr u8 BMI088_ACC_INT2_DRDY_INTERRUPT = (0x1 << BMI088_ACC_INT2_DRDY_INTERRUPT_SHFITS);
constexpr u8 BMI088_ACC_INT1_DRDY_INTERRUPT_SHFITS = 0x2;
constexpr u8 BMI088_ACC_INT1_DRDY_INTERRUPT = (0x1 << BMI088_ACC_INT1_DRDY_INTERRUPT_SHFITS);

constexpr u8 BMI088_ACC_SELF_TEST = 0x6D;
constexpr u8 BMI088_ACC_SELF_TEST_OFF = 0x00;
constexpr u8 BMI088_ACC_SELF_TEST_POSITIVE_SIGNAL = 0x0D;
constexpr u8 BMI088_ACC_SELF_TEST_NEGATIVE_SIGNAL = 0x09;

constexpr u8 BMI088_ACC_PWR_CONF = 0x7C;
constexpr u8 BMI088_ACC_PWR_SUSPEND_MODE = 0x03;
constexpr u8 BMI088_ACC_PWR_ACTIVE_MODE = 0x00;

constexpr u8 BMI088_ACC_PWR_CTRL = 0x7D;
constexpr u8 BMI088_ACC_ENABLE_ACC_OFF = 0x00;
constexpr u8 BMI088_ACC_ENABLE_ACC_ON = 0x04;

constexpr u8 BMI088_ACC_SOFTRESET = 0x7E;
constexpr u8 BMI088_ACC_SOFTRESET_VALUE = 0xB6;

constexpr u8 BMI088_GYRO_CHIP_ID = 0x00;
constexpr u8 BMI088_GYRO_CHIP_ID_VALUE = 0x0F;

constexpr u8 BMI088_GYRO_X_L = 0x02;
constexpr u8 BMI088_GYRO_X_HPP = 0x03;
constexpr u8 BMI088_GYRO_Y_L = 0x04;
constexpr u8 BMI088_GYRO_Y_HPP = 0x05;
constexpr u8 BMI088_GYRO_Z_L = 0x06;
constexpr u8 BMI088_GYRO_Z_HPP = 0x07;

constexpr u8 BMI088_GYRO_INT_STAT_1 = 0x0A;
constexpr u8 BMI088_GYRO_DYDR_SHFITS = 0x7;
constexpr u8 BMI088_GYRO_DYDR = (0x1 << BMI088_GYRO_DYDR_SHFITS);

constexpr u8 BMI088_GYRO_RANGE = 0x0F;
constexpr u8 BMI088_GYRO_RANGE_SHFITS = 0x0;
constexpr u8 BMI088_GYRO_2000 = (0x0 << BMI088_GYRO_RANGE_SHFITS);
constexpr u8 BMI088_GYRO_1000 = (0x1 << BMI088_GYRO_RANGE_SHFITS);
constexpr u8 BMI088_GYRO_500 = (0x2 << BMI088_GYRO_RANGE_SHFITS);
constexpr u8 BMI088_GYRO_250 = (0x3 << BMI088_GYRO_RANGE_SHFITS);
constexpr u8 BMI088_GYRO_125 = (0x4 << BMI088_GYRO_RANGE_SHFITS);

constexpr u8 BMI088_GYRO_BANDWIDTH = 0x10;
// the first num means Output data rate, the second num means bandwidth
constexpr u8 BMI088_GYRO_BANDWIDTH_MUST_SET = 0x80;
constexpr u8 BMI088_GYRO_2000_532_HZ = 0x00;
constexpr u8 BMI088_GYRO_2000_230_HZ = 0x01;
constexpr u8 BMI088_GYRO_1000_116_HZ = 0x02;
constexpr u8 BMI088_GYRO_400_47_HZ = 0x03;
constexpr u8 BMI088_GYRO_200_23_HZ = 0x04;
constexpr u8 BMI088_GYRO_100_12_HZ = 0x05;
constexpr u8 BMI088_GYRO_200_64_HZ = 0x06;
constexpr u8 BMI088_GYRO_100_32_HZ = 0x07;

constexpr u8 BMI088_GYRO_LPM1 = 0x11;
constexpr u8 BMI088_GYRO_NORMAL_MODE = 0x00;
constexpr u8 BMI088_GYRO_SUSPEND_MODE = 0x80;
constexpr u8 BMI088_GYRO_DEEP_SUSPEND_MODE = 0x20;

constexpr u8 BMI088_GYRO_SOFTRESET = 0x14;
constexpr u8 BMI088_GYRO_SOFTRESET_VALUE = 0xB6;

constexpr u8 BMI088_GYRO_CTRL = 0x15;
constexpr u8 BMI088_DRDY_OFF = 0x00;
constexpr u8 BMI088_DRDY_ON = 0x80;

constexpr u8 BMI088_GYRO_INT3_INT4_IO_CONF = 0x16;
constexpr u8 BMI088_GYRO_INT4_GPIO_MODE_SHFITS = 0x3;
constexpr u8 BMI088_GYRO_INT4_GPIO_PP = (0x0 << BMI088_GYRO_INT4_GPIO_MODE_SHFITS);
constexpr u8 BMI088_GYRO_INT4_GPIO_OD = (0x1 << BMI088_GYRO_INT4_GPIO_MODE_SHFITS);
constexpr u8 BMI088_GYRO_INT4_GPIO_LVL_SHFITS = 0x2;
constexpr u8 BMI088_GYRO_INT4_GPIO_LOW = (0x0 << BMI088_GYRO_INT4_GPIO_LVL_SHFITS);
constexpr u8 BMI088_GYRO_INT4_GPIO_HIGH = (0x1 << BMI088_GYRO_INT4_GPIO_LVL_SHFITS);
constexpr u8 BMI088_GYRO_INT3_GPIO_MODE_SHFITS = 0x1;
constexpr u8 BMI088_GYRO_INT3_GPIO_PP = (0x0 << BMI088_GYRO_INT3_GPIO_MODE_SHFITS);
constexpr u8 BMI088_GYRO_INT3_GPIO_OD = (0x1 << BMI088_GYRO_INT3_GPIO_MODE_SHFITS);
constexpr u8 BMI088_GYRO_INT3_GPIO_LVL_SHFITS = 0x0;
constexpr u8 BMI088_GYRO_INT3_GPIO_LOW = (0x0 << BMI088_GYRO_INT3_GPIO_LVL_SHFITS);
constexpr u8 BMI088_GYRO_INT3_GPIO_HIGH = (0x1 << BMI088_GYRO_INT3_GPIO_LVL_SHFITS);

constexpr u8 BMI088_GYRO_INT3_INT4_IO_MAP = 0x18;

constexpr u8 BMI088_GYRO_DRDY_IO_OFF = 0x00;
constexpr u8 BMI088_GYRO_DRDY_IO_INT3 = 0x01;
constexpr u8 BMI088_GYRO_DRDY_IO_INT4 = 0x80;
constexpr u8 BMI088_GYRO_DRDY_IO_BOTH = (BMI088_GYRO_DRDY_IO_INT3 | BMI088_GYRO_DRDY_IO_INT4);

constexpr u8 BMI088_GYRO_SELF_TEST = 0x3C;
constexpr u8 BMI088_GYRO_RATE_OK_SHFITS = 0x4;
constexpr u8 BMI088_GYRO_RATE_OK = (0x1 << BMI088_GYRO_RATE_OK_SHFITS);
constexpr u8 BMI088_GYRO_BIST_FAIL_SHFITS = 0x2;
constexpr u8 BMI088_GYRO_BIST_FAIL = (0x1 << BMI088_GYRO_BIST_FAIL_SHFITS);
constexpr u8 BMI088_GYRO_BIST_RDY_SHFITS = 0x1;
constexpr u8 BMI088_GYRO_BIST_RDY = (0x1 << BMI088_GYRO_BIST_RDY_SHFITS);
constexpr u8 BMI088_GYRO_TRIG_BIST_SHFITS = 0x0;
constexpr u8 BMI088_GYRO_TRIG_BIST = (0x1 << BMI088_GYRO_TRIG_BIST_SHFITS);

/// 初始化操作：寄存器地址、写入值、校验失败时记录的错误码
struct InitOp {
  u8 reg;
  u8 value;
  BMI088Status error;
};

/// BMI088加速度计初始化序列
constexpr InitOp kAccelInitSequence[] = {
    {BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON, BMI088Status::ACC_PWR_CTRL_ERROR},
    {BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE, BMI088Status::ACC_PWR_CONF_ERROR},
    {BMI088_ACC_CONF, BMI088_ACC_NORMAL | BMI088_ACC_800_HZ | BMI088_ACC_CONF_MUST_Set,
     BMI088Status::ACC_CONF_ERROR},
    {BMI088_ACC_RANGE, BMI088_ACC_RANGE_3G, BMI088Status::ACC_RANGE_ERROR},
    {BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW,
     BMI088Status::INT1_IO_CTRL_ERROR},
    {BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT, BMI088Status::INT_MAP_DATA_ERROR},
};

/// BMI088陀螺仪初始化序列
constexpr InitOp kGyroInitSequence[] = {
    {BMI088_GYRO_RANGE, BMI088_GYRO_2000, BMI088Status::GYRO_RANGE_ERROR},
    {BMI088_GYRO_BANDWIDTH, BMI088_GYRO_1000_116_HZ | BMI088_GYRO_BANDWIDTH_MUST_SET,
     BMI088Status::GYRO_BANDWIDTH_ERROR},
    {BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, BMI088Status::GYRO_LPM1_ERROR},
    {BMI088_GYRO_CTRL, BMI088_DRDY_ON, BMI088Status::GYRO_CTRL_ERROR},
    {BMI088_GYRO_INT3_INT4_IO_CONF, BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW,
     BMI088Status::GYRO_INT3_INT4_IO_CONF_ERROR},
    {BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, BMI088Status::GYRO_INT3_INT4_IO_MAP_ERROR},
};

}  // namespace

/**
 * @param hspi                  SPI外设句柄
 * @param cs1_accel_gpio_port   加速度计片选引脚所在GPIO端口
 * @param cs1_accel_pin         加速度计片选引脚编号
 * @param cs1_gyro_gpio_port    陀螺仪片选引脚所在GPIO端口
 * @param cs1_gyro_pin          陀螺仪片选引脚编号
 */
BMI088::BMI088(SPI_HandleTypeDef &hspi, GPIO_TypeDef *cs1_accel_gpio_port, u16 cs1_accel_pin,
               GPIO_TypeDef *cs1_gyro_gpio_port, u16 cs1_gyro_pin)
    : accel_port_{&hspi, cs1_accel_gpio_port, cs1_accel_pin},
      gyro_port_{&hspi, cs1_gyro_gpio_port, cs1_gyro_pin} {
  HAL_GPIO_WritePin(accel_port_.cs_port, accel_port_.cs_pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(gyro_port_.cs_port, gyro_port_.cs_pin, GPIO_PIN_SET);
  this->InitGyroscope();
  this->InitAccelerometer();
}

/**
 * @brief 写一个寄存器
 * @param port  SPI通道
 * @param reg   寄存器地址
 * @param value 待写入的值
 */
void BMI088::WriteRegister(const SpiPort &port, u8 reg, u8 value) {
  u8 buf[2] = {reg, value};
  HAL_GPIO_WritePin(port.cs_port, port.cs_pin, GPIO_PIN_RESET);
  HAL_SPI_Transmit(port.hspi, buf, static_cast<uint16_t>(sizeof(buf)), kSpiTimeoutMs);
  HAL_GPIO_WritePin(port.cs_port, port.cs_pin, GPIO_PIN_SET);
}

/**
 * @brief 从寄存器连续读取数据
 * @param port SPI通道
 * @param reg  起始寄存器地址
 * @param dst  接收缓冲区
 * @param size 读取长度
 * @note  加速度计的SPI读操作第一个字节是dummy byte，陀螺仪没有
 */
void BMI088::ReadRegisters(const SpiPort &port, u8 reg, u8 *dst, usize size) {
  u8 addr = reg | 0x80;
  HAL_GPIO_WritePin(port.cs_port, port.cs_pin, GPIO_PIN_RESET);
  HAL_SPI_Transmit(port.hspi, &addr, 1, kSpiTimeoutMs);
  HAL_SPI_Receive(port.hspi, dst, static_cast<uint16_t>(size), kSpiTimeoutMs);
  HAL_GPIO_WritePin(port.cs_port, port.cs_pin, GPIO_PIN_SET);
}

/**
 * @brief 初始化加速度计
 */
void BMI088::InitAccelerometer() {
  u8 buf[2]{};

  // 检查通信是否正常
  ReadRegisters(accel_port_, BMI088_ACC_CHIP_ID, buf, 2);
  Sleep(BMI088_COM_WAIT_SENSOR_TIME);
  ReadRegisters(accel_port_, BMI088_ACC_CHIP_ID, buf, 2);
  Sleep(BMI088_COM_WAIT_SENSOR_TIME);

  // soft reset一次
  WriteRegister(accel_port_, BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
  Sleep(BMI088_LONG_DELAY_TIME);

  // 再次检查通信是否正常
  ReadRegisters(accel_port_, BMI088_ACC_CHIP_ID, buf, 2);
  Sleep(BMI088_COM_WAIT_SENSOR_TIME);
  ReadRegisters(accel_port_, BMI088_ACC_CHIP_ID, buf, 2);
  Sleep(BMI088_COM_WAIT_SENSOR_TIME);

  // 检查"who am I"寄存器值是否正确，第一个字节是dummy byte
  if (buf[1] != BMI088_ACC_CHIP_ID_VALUE) {
    this->status_ = BMI088Status::NO_SENSOR;
  }

  // 发送初始化序列，有错误则设置status为对应错误码
  for (const auto &operation : kAccelInitSequence) {
    WriteRegister(accel_port_, operation.reg, operation.value);
    Sleep(BMI088_COM_WAIT_SENSOR_TIME);
    ReadRegisters(accel_port_, operation.reg, buf, 2);
    Sleep(BMI088_COM_WAIT_SENSOR_TIME);

    if (buf[1] != operation.value) {
      this->status_ = operation.error;
    }
  }
}

/**
 * @brief 初始化陀螺仪
 */
void BMI088::InitGyroscope() {
  u8 buf[1]{};

  // 检查通信是否正常
  ReadRegisters(gyro_port_, BMI088_GYRO_CHIP_ID, buf, 1);
  Sleep(BMI088_COM_WAIT_SENSOR_TIME);
  ReadRegisters(gyro_port_, BMI088_GYRO_CHIP_ID, buf, 1);
  Sleep(BMI088_COM_WAIT_SENSOR_TIME);

  // soft reset一次
  WriteRegister(gyro_port_, BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
  Sleep(BMI088_LONG_DELAY_TIME);

  // 再次检查通信是否正常
  ReadRegisters(gyro_port_, BMI088_GYRO_CHIP_ID, buf, 1);
  Sleep(BMI088_COM_WAIT_SENSOR_TIME);
  ReadRegisters(gyro_port_, BMI088_GYRO_CHIP_ID, buf, 1);
  Sleep(BMI088_COM_WAIT_SENSOR_TIME);

  // 检查"who am I"寄存器值是否正确
  if (buf[0] != BMI088_GYRO_CHIP_ID_VALUE) {
    this->status_ = BMI088Status::NO_SENSOR;
  }

  // 发送初始化序列，有错误则设置status为对应错误码
  for (const auto &operation : kGyroInitSequence) {
    WriteRegister(gyro_port_, operation.reg, operation.value);
    Sleep(BMI088_COM_WAIT_SENSOR_TIME);
    ReadRegisters(gyro_port_, operation.reg, buf, 1);
    Sleep(BMI088_COM_WAIT_SENSOR_TIME);

    if (buf[0] != operation.value) {
      this->status_ = operation.error;
    }
  }
}

/**
 * @brief 更新传感器数据
 */
void BMI088::Update() {
  u8 accel_buf[7]{};
  u8 gyro_buf[6]{};

  this->ReadRegisters(accel_port_, BMI088_ACCEL_XOUT_L, accel_buf, sizeof(accel_buf));
  const f32 accel_sensitivity = BMI088_ACCEL_SENSITIVITY[(u8)this->accel_range_];
  this->accel_[0] = static_cast<i16>(accel_buf[2] << 8 | accel_buf[1]) * accel_sensitivity;
  this->accel_[1] = static_cast<i16>(accel_buf[4] << 8 | accel_buf[3]) * accel_sensitivity;
  this->accel_[2] = static_cast<i16>(accel_buf[6] << 8 | accel_buf[5]) * accel_sensitivity;

  this->ReadRegisters(gyro_port_, BMI088_GYRO_X_L, gyro_buf, sizeof(gyro_buf));
  const f32 gyro_sensitivity = BMI088_GYRO_SENSITIVITY[(u8)this->gyro_range_];
  this->gyro_[0] = static_cast<i16>(gyro_buf[1] << 8 | gyro_buf[0]) * gyro_sensitivity;
  this->gyro_[1] = static_cast<i16>(gyro_buf[3] << 8 | gyro_buf[2]) * gyro_sensitivity;
  this->gyro_[2] = static_cast<i16>(gyro_buf[5] << 8 | gyro_buf[4]) * gyro_sensitivity;

  u8 temp_buf[3]{};
  this->ReadRegisters(accel_port_, BMI088_TEMP_M, temp_buf, sizeof(temp_buf));

  auto bmi088_raw_temp = static_cast<i16>(temp_buf[1] << 3 | temp_buf[2] >> 5);
  if (bmi088_raw_temp > 1023) {
    bmi088_raw_temp -= 2048;
  }
  this->temperature_ = bmi088_raw_temp * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
}

/**
 * @brief   获取传感器状态
 * @return  传感器状态
 */
BMI088Status BMI088::status() const { return this->status_; }

/**
 * @brief   获取传感器温度
 * @return  传感器温度
 */
f32 BMI088::temperature() const { return this->temperature_; }

/**
 * @return  陀螺仪X轴数据(rad/s)
 */
f32 BMI088::gyro_x() const { return this->gyro_[0]; }

/**
 * @return  陀螺仪Y轴数据(rad/s)
 */
f32 BMI088::gyro_y() const { return this->gyro_[1]; }

/**
 * @return  陀螺仪Z轴数据(rad/s)
 */
f32 BMI088::gyro_z() const { return this->gyro_[2]; }

/**
 * @return  加速度计X轴数据(m/s^2)
 */
f32 BMI088::accel_x() const { return this->accel_[0]; }

/**
 * @return  加速度计Y轴数据(m/s^2)
 */
f32 BMI088::accel_y() const { return this->accel_[1]; }

/**
 * @return  加速度计Z轴数据(m/s^2)
 */
f32 BMI088::accel_z() const { return this->accel_[2]; }

}  // namespace rm::device

#endif  // HAL_SPI_MODULE_ENABLED && HAL_GPIO_MODULE_ENABLED