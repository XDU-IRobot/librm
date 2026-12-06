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
 * @file  librm/modules/cli/program_device.hpp
 * @brief 设备管理器命令
 */

#ifndef LIBRM_MODULES_CLI_PROGRAM_DEVICE_HPP
#define LIBRM_MODULES_CLI_PROGRAM_DEVICE_HPP

#include <cstring>

#include "embedded_cli.h"

#include "librm/device/device.hpp"
#include "librm/modules/cli/program.hpp"

namespace rm::modules {

namespace detail {

/**
 * @brief 打印设备表格的表头
 */
void PrintDeviceTableHeader(EmbeddedCli *cli);

/**
 * @brief 打印一个设备在表格中的一行
 */
void PrintDeviceTableRow(EmbeddedCli *cli, device::Device *device);

}  // namespace detail

/**
 * @brief 把一个 DeviceManager 包装成 embedded_cli 命令
 * @tparam Manager DeviceManager 类型，一般由构造函数的类模板参数推导自动得到
 * @details 提供两个子命令：
 *          - summary：原样输出 DeviceManager::GetSummaryString() 的结果
 *          - list：以表格形式列出所有设备的 name、在线状态、最后一次心跳时间和 UUID
 * @note  只读取 DeviceManager 已有的数据，不调用 Update()，设备状态仍由应用周期刷新。
 * @note  DeviceManager 必须比 EmbeddedCli 实例活得久。
 * @note  用法：
 * @code
 * rm::modules::DeviceCliProgram program{device_manager};
 * cli.RegisterProgram("device", &program);
 * @endcode
 */
template <typename Manager>
class DeviceCliProgram : public CliProgramInterface {
 public:
  explicit DeviceCliProgram(const Manager &manager) : manager_(&manager) {}

  void operator()(EmbeddedCli *cli, char *args) override {
    const char *subcommand = embeddedCliGetToken(args, 1);

    if (subcommand == nullptr) {
      embeddedCliPrint(cli, kUsage);
    } else if (std::strcmp(subcommand, "summary") == 0) {
      const auto summary = manager_->GetSummaryString();
      embeddedCliPrint(cli, summary.c_str());
    } else if (std::strcmp(subcommand, "list") == 0) {
      detail::PrintDeviceTableHeader(cli);
      for (const auto &entry : manager_->devices()) {
        detail::PrintDeviceTableRow(cli, entry.device);
      }
    } else {
      embeddedCliPrint(cli, "Unknown subcommand. Usage: <list|summary>");
    }
  }

  [[nodiscard]] const char *help() const override { return "Device status. Usage: <list|summary>"; }

 private:
  static constexpr const char *kUsage = "Usage: <list|summary>";

  const Manager *manager_;
};

}  // namespace rm::modules

#endif  // LIBRM_MODULES_CLI_PROGRAM_DEVICE_HPP
