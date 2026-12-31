/**
 * @file leaf_settings.cpp
 * @brief Implementation of leaf_settings.hpp.
 */

#include "leaf_settings.hpp"

#include <cmath>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace horus_bt
{

std::shared_ptr<DeviceClient> deviceOf(
  const Context & context, const BT::Expected<std::string> & name, const std::string & leaf)
{
  if (!name) {
    if (context.devices.empty()) {
      throw std::invalid_argument(leaf + ": the setup has no device");
    }
    if (context.devices.size() != 1) {
      throw std::invalid_argument(leaf + " needs device=\"...\": there is not exactly one");
    }
    return context.devices.begin()->second;
  }
  const auto device = context.devices.find(name.value());
  if (device == context.devices.end()) {
    throw std::invalid_argument("there is no device " + name.value());
  }
  return device->second;
}

std::map<std::string, double> readNumbers(
  const std::string & written, const std::string & leaf, const std::string & setting)
{
  std::map<std::string, double> numbers;
  std::istringstream words(written);
  std::string word;
  while (words >> word) {
    const auto equal = word.find('=');
    std::size_t used = 0;
    double number = NAN;
    try {
      number = std::stod(word.substr(equal + 1), &used);
    } catch (const std::exception &) {
      used = 0;
    }
    if (
      equal == std::string::npos || equal == 0 || used != word.size() - equal - 1 ||
      !std::isfinite(number) || !numbers.emplace(word.substr(0, equal), number).second) {
      throw std::invalid_argument(leaf + ": '" + word + "' is no " + setting + ", or twice");
    }
  }
  if (numbers.empty()) {
    throw std::invalid_argument(leaf + " needs " + setting);
  }
  return numbers;
}

}  // namespace horus_bt
