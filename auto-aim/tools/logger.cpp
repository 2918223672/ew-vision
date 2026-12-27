#include "logger.hpp"

#include <fmt/chrono.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
//日志打印
namespace tools
{
namespace
{
std::shared_ptr<spdlog::logger> logger_;
std::string log_directory_ = "logs";
std::mutex logger_mutex_;

void set_logger()
{
  std::filesystem::create_directories(log_directory_);
  auto file_name = fmt::format(
    "{}/{:%Y-%m-%d_%H-%M-%S}.log", log_directory_, std::chrono::system_clock::now());
  if (const auto * id = std::getenv("EW_VISUAL_DIAG_ID")) {
    const std::string run_id(id);
    if (run_id.empty() || run_id.find_first_not_of("0123456789-_") != std::string::npos)
      throw std::invalid_argument("Invalid EW_VISUAL_DIAG_ID");
    file_name = fmt::format("{}/{}.log", log_directory_, run_id);
    // 联动采集必须独占本次文件，不能让 spdlog 追加到已有记录。
    auto * file = std::fopen(file_name.c_str(), "wx");
    if (!file) throw std::system_error(errno, std::generic_category(), file_name);
    std::fclose(file);
    fmt::print("视觉日志 {}\n", std::filesystem::absolute(file_name).string());
  }
  auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(file_name, false);
  // 逐帧 trace 只进文件，沿用每秒 info 汇总时的刷新，避免终端刷屏。
  file_sink->set_level(spdlog::level::trace);

  auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
  console_sink->set_level(spdlog::level::debug);

  logger_ = std::make_shared<spdlog::logger>("", spdlog::sinks_init_list{file_sink, console_sink});
  logger_->set_level(spdlog::level::trace);
  logger_->flush_on(spdlog::level::info);
}

}  // namespace

std::shared_ptr<spdlog::logger> logger()
{
  std::lock_guard<std::mutex> lock(logger_mutex_);
  if (!logger_) set_logger();
  return logger_;
}

void configure_logger(const std::string & directory)
{
  if (directory.empty()) throw std::invalid_argument("log directory must not be empty");
  std::lock_guard<std::mutex> lock(logger_mutex_);
  std::filesystem::create_directories(directory);
  log_directory_ = directory;
  if (logger_) {
    logger_->flush();
    logger_.reset();
  }
}

}  // namespace tools
