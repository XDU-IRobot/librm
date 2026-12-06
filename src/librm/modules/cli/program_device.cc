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
 * @file  librm/modules/cli/program_device.cc
 * @brief 设备管理器命令
 */

#include "program_device.hpp"

#include <chrono>
#include <cstring>

#include <etl/format_spec.h>
#include <etl/to_string.h>

namespace rm::modules {

namespace {

constexpr usize kNameWidth = 16;
constexpr usize kStatusWidth = 9;
constexpr usize kLastSeenWidth = 13;

const char *StatusName(device::Device::Status status) {
  switch (status) {
    case device::Device::kOk:
      return "OK";
    case device::Device::kFault:
      return "FAULT";
    case device::Device::kOffline:
      return "OFFLINE";
    case device::Device::kUnknown:
    default:
      return "UNKNOWN";
  }
}

/**
 * @brief 追加一列，不足 width 个字符的部分用空格补齐，列后固定加一个空格
 * @note  内容比 width 长时原样输出，只保证与下一列之间有一个空格
 */
void AppendColumn(etl::string<96> &line, const char *str, usize width) {
  line += str;
  for (usize i = std::strlen(str); i < width; ++i) {
    line += ' ';
  }
  line += ' ';
}

}  // namespace

void detail::PrintDeviceTableHeader(EmbeddedCli *cli) {
  etl::string<96> line;
  AppendColumn(line, "NAME", kNameWidth);
  AppendColumn(line, "STATUS", kStatusWidth);
  AppendColumn(line, "LAST_SEEN(ms)", kLastSeenWidth);
  line += "UUID";
  embeddedCliPrint(cli, line.c_str());
}

void detail::PrintDeviceTableRow(EmbeddedCli *cli, device::Device *device) {
  using TimePoint = decltype(device->last_seen());

  etl::string<96> line;
  const auto name = device->name();
  AppendColumn(line, name.c_str(), kNameWidth);

  AppendColumn(line, StatusName(device->online_status()), kStatusWidth);

  const TimePoint last_seen_time = device->last_seen();
  etl::string<24> last_seen;
  if (last_seen_time == TimePoint::min()) {
    last_seen = "-";
  } else {
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(last_seen_time.time_since_epoch()).count();
    etl::to_string(static_cast<i64>(ms), last_seen);
  }
  AppendColumn(line, last_seen.c_str(), kLastSeenWidth);

  etl::string<16> uuid;
  etl::format_spec format;
  format.hex().width(16).fill('0');
  etl::to_string(device->uuid(), uuid, format);
  line += uuid;

  embeddedCliPrint(cli, line.c_str());
}

}  // namespace rm::modules
