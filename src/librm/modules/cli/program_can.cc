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
 * @file  librm/modules/cli/program_can.cc
 * @brief CAN 总线调试命令
 */

#include "program_can.hpp"

namespace rm::modules {

bool CanSendCliProgram::ParseFrame(char *args, hal::CanFrame &frame) {
  const char *id_text = embeddedCliGetToken(args, 1);
  if (id_text == nullptr) {
    return false;
  }

  char *end = nullptr;
  const unsigned long id = std::strtoul(id_text, &end, 0);
  if (end == id_text || *end != '\0' || id > 0x7FF) {
    return false;
  }
  frame.std_id = static_cast<u16>(id);

  usize length = 0;
  for (u16 position = 2;; ++position) {
    const char *byte_text = embeddedCliGetToken(args, position);
    if (byte_text == nullptr) {
      break;
    }
    if (length >= frame.data.size()) {
      return false;
    }
    const unsigned long value = std::strtoul(byte_text, &end, 16);
    if (end == byte_text || *end != '\0' || value > 0xFF) {
      return false;
    }
    frame.data[length++] = static_cast<u8>(value);
  }

  if (!hal::CanFrame::IsLegalLength(length)) {
    return false;
  }
  frame.dlc = static_cast<hal::CanFrame::Dlc>(length);
  frame.is_fd_frame = length > 8;
  return true;
}

void CanSendCliProgram::operator()(EmbeddedCli *cli, char *args) {
  hal::CanFrame frame{};
  if (!ParseFrame(args, frame)) {
    embeddedCliPrint(cli, kUsage);
    return;
  }

  can_->Write(frame);
  embeddedCliPrint(cli, "sent");
}

}  // namespace rm::modules
