#ifndef TOOLS__LOGGER_HPP
#define TOOLS__LOGGER_HPP

#include <spdlog/spdlog.h>

#include <string>

namespace tools
{
std::shared_ptr<spdlog::logger> logger();
void configure_logger(const std::string & directory);

}  // namespace tools

#endif  // TOOLS__LOGGER_HPP
