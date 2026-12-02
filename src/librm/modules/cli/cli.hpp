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
 * @file  librm/modules/cli/cli.hpp
 * @brief embedded_cli 的命令行封装
 */

#ifndef LIBRM_MODULES_CLI_CLI_HPP
#define LIBRM_MODULES_CLI_CLI_HPP

#include <array>

#include <etl/circular_buffer.h>
#include <etl/span.h>

#include "embedded_cli.h"

#include "librm/exception.hpp"
#include "librm/hal/serial_interface.hpp"
#include "librm/modules/cli/program.hpp"
#include "librm/modules/cli/program_can.hpp"
#include "librm/modules/cli/program_device.hpp"
#include "librm/typedefs.hpp"

namespace rm::modules {

/**
 * @brief 把 embedded_cli 接到串口上，负责缓冲区管理和收发调度
 * @tparam CliBufferSize embedded_cli 内部结构（命令缓冲、历史记录、binding 表等）占用的空间
 * @tparam TxBufferSize  输出环形缓冲区容量
 * @details 用户只需要提供一个支持异步收发的串口，然后周期调用 Process()：
 *          - Init() 在内部创建 EmbeddedCli 实例并注册串口接收回调
 *          - Process() 在任务上下文里处理输入，并把积压的输出分批交给串口
 *          - 命令通过 cli() 拿到 EmbeddedCli 指针后自行用 embeddedCliAddBinding 注册
 * @note  Process() 必须在任务上下文（主循环）里调用，不要在中断里调用。
 * @note  输出先进环形缓冲区再交给串口，缓冲区满时覆盖最旧的数据，
 *        因此单条命令的输出不能超过 TxBufferSize。
 * @note  构造和 Init() 都不做动态内存分配。
 * @note  默认尺寸能装下 30 个设备左右的表格输出，按实际命令调整。
 */
template <usize CliBufferSize = 1024, usize TxBufferSize = 4096>
class Cli {
 public:
  /**
   * @param serial 异步收发的串口，生命周期必须长于本对象
   */
  explicit Cli(hal::AsyncSerialInterface &serial) : serial_(&serial) {}

  Cli(const Cli &) = delete;
  Cli &operator=(const Cli &) = delete;

  /**
   * @brief 创建 EmbeddedCli 实例并开始从串口接收数据
   */
  void Init() {
    EmbeddedCliConfig config = *embeddedCliDefaultConfig();
    config.cliBuffer = cli_buffer_;
    config.cliBufferSize = sizeof(cli_buffer_);

    cli_ = embeddedCliNew(&config);
    if (cli_ == nullptr) {
      Throw(runtime_error("Cli: cli buffer too small"));
    }

    // 回调里拿不到 this，借用 appContext 把实例指针传过去
    cli_->appContext = this;
    cli_->writeChar = WriteChar;

    serial_->AttachRxCallback([this](etl::span<const u8> data) {
      // 接收回调在中断里，embedded_cli 允许从单一中断上下文喂字符
      for (const u8 byte : data) {
        embeddedCliReceiveChar(cli_, byte);
      }
    });
  }

  /**
   * @brief 处理接收到的字符并发送积压的输出
   */
  void Process() {
    embeddedCliProcess(cli_);
    PushTxBuffer();
  }

  /**
   * @return 内部的 EmbeddedCli 实例，用于注册命令
   */
  [[nodiscard]] EmbeddedCli *cli() { return cli_; }

  /**
   * @brief 注册一条命令
   * @param name    命令名，必须是静态生命周期的字符串
   * @param program 命令对象，生命周期必须长于本对象
   * @note  binding 数量达到上限时抛异常
   */
  void RegisterProgram(const char *name, CliProgramInterface *program) {
    if (!embeddedCliAddBinding(cli_, MakeCliBinding(name, *program))) {
      Throw(runtime_error("Cli: too many bindings"));
    }
  }

 private:
  static void WriteChar(EmbeddedCli *cli, char c) { static_cast<Cli *>(cli->appContext)->tx_buffer_.push(c); }

  void PushTxBuffer() {
    if (serial_->IsTxBusy() || tx_buffer_.empty()) {
      return;
    }

    // 环形缓冲区不连续，整段复制到发送缓冲区后再交给串口
    usize len = 0;
    while (!tx_buffer_.empty()) {
      tx_data_[len++] = static_cast<u8>(tx_buffer_.front());
      tx_buffer_.pop();
    }
    serial_->WriteAsync(tx_data_.data(), len, nullptr);
  }

  hal::AsyncSerialInterface *serial_;
  CLI_UINT cli_buffer_[BYTES_TO_CLI_UINTS(CliBufferSize)];
  etl::circular_buffer<char, TxBufferSize> tx_buffer_;
  /// 交给串口的连续发送缓冲区，DMA/IT 直接从这里取数据，发送完成前内容不能改
  std::array<u8, TxBufferSize> tx_data_;
  EmbeddedCli *cli_{nullptr};
};

}  // namespace rm::modules

#endif  // LIBRM_MODULES_CLI_CLI_HPP
