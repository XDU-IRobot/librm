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
 * @file  librm/modules/cli/program_can.hpp
 * @brief CAN 总线调试命令
 */

#ifndef LIBRM_MODULES_CLI_PROGRAM_CAN_HPP
#define LIBRM_MODULES_CLI_PROGRAM_CAN_HPP

#include <cstdlib>
#include <cstring>

#include <etl/format_spec.h>
#include <etl/string.h>
#include <etl/to_string.h>

#include "embedded_cli.h"

#include "librm/hal/can_interface.hpp"
#include "librm/modules/cansniffer.hpp"
#include "librm/modules/cli/program.hpp"
#include "librm/typedefs.hpp"

namespace rm::modules {

/**
 * @brief 把 CanSniffer 包装成 embedded_cli 命令
 * @tparam Sniffer CanSniffer 类型，一般由构造函数的类模板参数推导自动得到
 * @details 提供两个子命令：
 *          - list：所有已统计 ID 的表格
 *          - id <can_id>：单个 ID 的详细统计
 * @note  只读取统计结果，不调用 CanSniffer::Update()，报文归并仍由应用周期驱动。
 * @note  标准帧 ID 数量很多时，list 的输出可能超过 Cli 的发送缓冲区容量。
 * @note  用法：
 * @code
 * rm::modules::CanSniffer<> sniffer(can);
 * rm::modules::CanSnifferCliProgram program{sniffer};
 * cli.RegisterProgram("cansniffer", &program);
 * @endcode
 */
template <typename Sniffer>
class CanSnifferCliProgram : public CliProgramInterface {
 public:
  explicit CanSnifferCliProgram(const Sniffer &sniffer) : sniffer_(&sniffer) {}

  void operator()(EmbeddedCli *cli, char *args) override {
    const char *subcommand = embeddedCliGetToken(args, 1);

    if (subcommand == nullptr) {
      embeddedCliPrint(cli, kUsage);
    } else if (std::strcmp(subcommand, "list") == 0) {
      PrintTableHeader(cli);
      for (const CanIdStats &stats : sniffer_->stats()) {
        PrintTableRow(cli, stats);
      }
    } else if (std::strcmp(subcommand, "id") == 0) {
      u16 id = 0;
      const char *id_text = embeddedCliGetToken(args, 2);
      if (id_text == nullptr || !ParseId(id_text, id)) {
        embeddedCliPrint(cli, "Usage: id <can_id>");
        return;
      }
      const auto stats = sniffer_->stats(id);
      if (!stats) {
        embeddedCliPrint(cli, "No frame seen for this ID");
        return;
      }
      PrintDetail(cli, *stats);
    } else {
      embeddedCliPrint(cli, "Unknown subcommand. Usage: <list|id>");
    }
  }

  [[nodiscard]] const char *help() const override { return "CAN bus sniffer. Usage: <list|id>"; }

 private:
  static constexpr const char *kUsage = "Usage: <list|id>";

  static constexpr usize kIdWidth = 6;
  static constexpr usize kDlcWidth = 4;
  static constexpr usize kCountWidth = 9;
  static constexpr usize kRateWidth = 10;
  static constexpr usize kDevWidth = 10;

  /**
   * @brief 解析文本形式的 CAN 标准帧 ID，支持十进制和 0x 开头的十六进制
   * @param text 待解析的文本
   * @param id   解析结果
   * @return 解析成功返回 true
   */
  static bool ParseId(const char *text, u16 &id) {
    char *end = nullptr;
    const unsigned long value = std::strtoul(text, &end, 0);
    if (end == text || *end != '\0' || value > 0x7FF) {
      return false;
    }
    id = static_cast<u16>(value);
    return true;
  }

  /**
   * @brief 追加一列，不足 width 个字符的部分在左侧用空格补齐，列后固定加一个空格
   */
  static void AppendRightColumn(etl::istring &line, const char *text, usize width) {
    for (usize i = std::strlen(text); i < width; ++i) {
      line.push_back(' ');
    }
    line += text;
    line.push_back(' ');
  }

  static void AppendUint(etl::istring &line, u32 value, usize width) {
    etl::string<12> text;
    etl::to_string(value, text);
    AppendRightColumn(line, text.c_str(), width);
  }

  static void AppendFloat(etl::istring &line, f32 value, usize width, u32 precision) {
    etl::string<20> text;
    etl::format_spec format;
    format.precision(precision);
    etl::to_string(value, text, format);
    AppendRightColumn(line, text.c_str(), width);
  }

  /**
   * @brief 追加一个标准帧 ID，固定输出为 0x000 到 0x7FF 的形式
   */
  static void AppendCanId(etl::istring &line, u16 id, usize width) {
    static constexpr char kDigits[] = "0123456789ABCDEF";
    const char text[] = {'0', 'x', kDigits[(id >> 8) & 0xFu], kDigits[(id >> 4) & 0xFu], kDigits[id & 0xFu], '\0'};
    AppendRightColumn(line, text, width);
  }

  static void PrintTableHeader(EmbeddedCli *cli) {
    etl::string<96> line;
    AppendRightColumn(line, "ID", kIdWidth);
    AppendRightColumn(line, "DLC", kDlcWidth);
    AppendRightColumn(line, "COUNT", kCountWidth);
    AppendRightColumn(line, "AVG(Hz)", kRateWidth);
    AppendRightColumn(line, "DEV(Hz)", kDevWidth);
    embeddedCliPrint(cli, line.c_str());
  }

  static void PrintTableRow(EmbeddedCli *cli, const CanIdStats &stats) {
    etl::string<96> line;
    AppendCanId(line, stats.id, kIdWidth);
    AppendUint(line, stats.dlc, kDlcWidth);
    AppendUint(line, stats.frame_count, kCountWidth);
    AppendFloat(line, stats.average_hz, kRateWidth, 1);
    AppendFloat(line, stats.stddev_hz, kDevWidth, 2);
    embeddedCliPrint(cli, line.c_str());
  }

  static void PrintDetail(EmbeddedCli *cli, const CanIdStats &stats) {
    etl::string<48> line = "ID        ";
    AppendCanId(line, stats.id, kIdWidth);
    embeddedCliPrint(cli, line.c_str());

    line = "DLC       ";
    AppendUint(line, stats.dlc, 0);
    embeddedCliPrint(cli, line.c_str());

    line = "FRAME     ";
    line += stats.is_fd_frame ? "FD" : "classic";
    embeddedCliPrint(cli, line.c_str());

    line = "COUNT     ";
    AppendUint(line, stats.frame_count, 0);
    embeddedCliPrint(cli, line.c_str());

    line = "AVG       ";
    AppendFloat(line, stats.average_hz, 0, 1);
    line += "Hz";
    embeddedCliPrint(cli, line.c_str());

    line = "STD DEV   ";
    AppendFloat(line, stats.stddev_hz, 0, 2);
    line += "Hz";
    embeddedCliPrint(cli, line.c_str());
  }

  const Sniffer *sniffer_;
};

/**
 * @brief 往 CAN 总线上发一帧
 * @details 命令格式为 `cansend <can_id> <byte> [byte...]`，例如：
 *          - cansend 0x201 11 22 33：发送 3 字节的经典 CAN 帧
 *          - cansend 201 01 02 03 04 05 06 07 08 09 0A：长度超过 8，自动按 FD 帧发送
 * @note  用法：
 * @code
 * rm::modules::CanSendCliProgram program{can};
 * cli.RegisterProgram("cansend", &program);
 * @endcode
 */
class CanSendCliProgram : public CliProgramInterface {
 public:
  /**
   * @param can 目标 CAN 总线，生命周期必须长于本对象
   */
  explicit CanSendCliProgram(hal::CanInterface &can) : can_(&can) {}

  void operator()(EmbeddedCli *cli, char *args) override;

  [[nodiscard]] const char *help() const override { return "Send one CAN frame. Usage: <can_id> <byte> [byte...]"; }

 private:
  static constexpr const char *kUsage = "Usage: <can_id> <byte> [byte...]";

  /**
   * @brief 把命令参数解析成 CAN 帧
   * @param args  tokenized 参数，第一个是 ID，之后依次是数据字节（十六进制）
   * @param frame 解析结果
   * @return 参数非法返回 false
   * @note  数据长度超过 8 字节时按 FD 帧发送
   */
  static bool ParseFrame(char *args, hal::CanFrame &frame);

  hal::CanInterface *can_;
};

}  // namespace rm::modules

#endif  // LIBRM_MODULES_CLI_PROGRAM_CAN_HPP
