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
 * @file  librm.hpp
 * @brief librm
 */

#ifndef LIBRM_HPP
#define LIBRM_HPP

/******** CORE ********/
#include "librm/thread_pool.hpp"
#include "librm/typedefs.hpp"
#include "librm/exception.hpp"
#include "librm/time.hpp"
/****************/

/******** HAL ********/
#include "librm/hal/can.hpp"
#include "librm/hal/gpio.hpp"
#include "librm/hal/serial.hpp"
#include "librm/hal/timer.hpp"
#if defined(LIBRM_PLATFORM_STM32)
#include "librm/hal/stm32/reboot.hpp"
#endif
/****************/

/******** PORTABLE DEVICE DRIVERS ********/
#include "librm/device/device.hpp"
#include "librm/device/portable/can_device.hpp"
#include "librm/device/portable/directdrive_motor.hpp"
#include "librm/device/portable/dji_motor.hpp"
#include "librm/device/portable/dm_motor.hpp"
#include "librm/device/portable/ht04_motor.hpp"
#include "librm/device/portable/unitree_motor.hpp"
#include "librm/device/portable/go8010_motor.hpp"
#include "librm/device/portable/lk_motor.hpp"
#include "librm/device/portable/zdt_stepper.hpp"
#include "librm/device/portable/hiwonder_servo.hpp"
#include "librm/device/portable/referee/referee.hpp"
#include "librm/device/portable/dr16.hpp"
#include "librm/device/portable/sbus.hpp"
#include "librm/device/portable/vt03.hpp"
#include "librm/device/portable/hipnuc_imu.hpp"
#include "librm/device/portable/hipnuc_imu_can.hpp"
#include "librm/device/portable/jy_me02_can.hpp"
#include "librm/device/portable/stp23l.hpp"
#include "librm/device/portable/znsv6t1.hpp"
#include "librm/device/portable/supercap.hpp"
#include "librm/device/portable/gk_supercap.hpp"
/****************/

#if defined(LIBRM_PLATFORM_STM32)
/******** STM32-ONLY DEVICE DRIVERS ********/
#include "librm/device/stm32/bmi088.hpp"
#include "librm/device/stm32/ist8310.hpp"
#include "librm/device/stm32/ws2812.hpp"
/****************/
#endif

/******** MODULES ********/
#include "librm/modules/ahrs/mahony.hpp"
#include "librm/modules/ahrs/quaternion_ekf.hpp"
#include "librm/modules/rpc/rpc_fdcan_transport.hpp"
#include "librm/modules/angle.hpp"
#include "librm/modules/buzzer_controller.hpp"
#include "librm/modules/cansniffer.hpp"
#include "librm/modules/chassis_fkik.hpp"
#include "librm/modules/cli/cli.hpp"
#include "librm/modules/crc.hpp"
#include "librm/modules/dsp_filters.hpp"
#include "librm/modules/encoder_counter.hpp"
#include "librm/modules/float16.hpp"
#include "librm/modules/keyboard_handler.hpp"
#include "librm/modules/motor_power_model.hpp"
#include "librm/modules/motor_calibrator.hpp"
#include "librm/modules/pid.hpp"
#include "librm/modules/rgb_led_controller.hpp"
#include "librm/modules/sequence_player.hpp"
#include "librm/modules/sparse_value_watcher.hpp"
#include "librm/modules/throttled_prio_queue.hpp"
#include "librm/modules/trajectory_limiter.hpp"
#include "librm/modules/threshold_trigger.hpp"
#include "librm/modules/utils.hpp"
#include "librm/modules/vofa_plotter.hpp"
/****************/

#endif  // LIBRM_HPP
