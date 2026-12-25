#ifndef TOOLS__LOGGER_HPP
#define TOOLS__LOGGER_HPP

#include <spdlog/spdlog.h>

#include <string>

namespace tools
{
// 在首次 logger() 之前调用可指定日志文件（如本次运行目录的 logs/system.log）。
// 未调用时保持原有行为：logs/<启动时间>.log。
void set_log_file(const std::string & file_path);
std::shared_ptr<spdlog::logger> logger();

}  // namespace tools

#endif  // TOOLS__LOGGER_HPP