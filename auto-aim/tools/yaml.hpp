#ifndef TOOLS__YAML_HPP
#define TOOLS__YAML_HPP

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>
#include <type_traits>
#include <string>

namespace tools
{
inline YAML::Node load(const std::string & path)
{
  try {
    const auto yaml = YAML::LoadFile(path);
    if (!yaml.IsMap()) throw std::runtime_error("configuration root must be a mapping: " + path);
    return yaml;
  } catch (const YAML::BadFile & e) {
    throw std::runtime_error(std::string("[YAML] Failed to load file: ") + e.what());
  } catch (const YAML::ParserException & e) {
    throw std::runtime_error(std::string("[YAML] Parser error: ") + e.what());
  }
}

template <typename T>
inline T read(const YAML::Node & yaml, const std::string & key)
{
  if (!yaml[key]) throw std::invalid_argument("[YAML] Required key not found: " + key);
  try {
    const auto value = yaml[key].as<T>();
    if constexpr (std::is_floating_point_v<T>) {
      if (!std::isfinite(value)) throw std::invalid_argument("[YAML] Non-finite value: " + key);
    }
    return value;
  } catch (const YAML::Exception & e) {
    throw std::invalid_argument("[YAML] Invalid " + key + ": " + e.what());
  }
}

// 仅在键缺失时使用默认值，类型错误不应悄悄回退。
template <typename T>
inline T read(const YAML::Node & yaml, const std::string & key, const T & fallback)
{
  return yaml[key] ? read<T>(yaml, key) : fallback;
}

}  // namespace tools

#endif  // TOOLS__YAML_HPP
