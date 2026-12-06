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
 * @file  librm/modules/cli/program.hpp
 * @brief 把普通对象适配成 embedded_cli 命令
 */

#ifndef LIBRM_MODULES_CLI_PROGRAM_HPP
#define LIBRM_MODULES_CLI_PROGRAM_HPP

#include "embedded_cli.h"

namespace rm::modules {

/**
 * @brief CLI 命令对象接口
 * @details 实现这个接口的类可以通过 Cli::RegisterProgram() 注册成一条命令。
 * @note  实现类对象的生命周期必须长于 EmbeddedCli 实例。
 */
class CliProgramInterface {
 public:
  virtual ~CliProgramInterface() = default;

  /**
   * @brief 执行命令
   * @param cli  用于输出的 EmbeddedCli 实例
   * @param args 已切分好的参数，用 embeddedCliGetToken() 逐项取出
   */
  virtual void operator()(EmbeddedCli *cli, char *args) = 0;

  /**
   * @return 帮助字符串，必须是静态生命周期
   */
  [[nodiscard]] virtual const char *help() const = 0;
};

/**
 * @brief 把 program 包装成 embedded_cli 的命令绑定
 * @param name    命令名，必须是静态生命周期的字符串
 * @param program 命令对象，生命周期必须长于 EmbeddedCli 实例
 * @param help    帮助字符串，省略时取 program.help()
 * @return 可直接传给 embeddedCliAddBinding 的绑定
 */
inline CliCommandBinding MakeCliBinding(const char *name, CliProgramInterface &program, const char *help = nullptr) {
  return CliCommandBinding{name, help != nullptr ? help : program.help(), true, &program,
                           [](EmbeddedCli *cli, char *args, void *context) {
                             static_cast<CliProgramInterface *>(context)->operator()(cli, args);
                           }};
}

}  // namespace rm::modules

#endif  // LIBRM_MODULES_CLI_PROGRAM_HPP
