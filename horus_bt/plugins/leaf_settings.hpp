/**
 * @file leaf_settings.hpp
 * @brief Reads the settings that several leaves have: the device, and numbers with their names.
 */

#ifndef LEAF_SETTINGS_HPP_
#define LEAF_SETTINGS_HPP_

#include <map>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "horus_bt/context.hpp"

namespace horus_bt
{

constexpr double kAnswer = 2.0; /**< longest wait for an answer [s] */

/**
 * @brief The device that a leaf names, or the only one.
 * @param context  With the devices.
 * @param name     The setting `device`, if it has one.
 * @param leaf     Its kind, for the reason.
 * @return Its client.
 * @throws std::invalid_argument when it is not clear which one.
 */
std::shared_ptr<DeviceClient> deviceOf(
  const Context & context, const BT::Expected<std::string> & name, const std::string & leaf);

/**
 * @brief Read numbers with their names, such as `right_knee_sagittal=0.1 left_knee_sagittal=0.1`.
 * @param written  `<name>=<number>`, separated by spaces.
 * @param leaf     The kind of leaf, for the reason.
 * @param setting  Its setting, for the reason, e.g. `pose="<joint>=<position> ..."`.
 * @return The numbers, by name.
 * @throws std::invalid_argument when there is none, or one is wrong or given twice.
 */
std::map<std::string, double> readNumbers(
  const std::string & written, const std::string & leaf, const std::string & setting);

}  // namespace horus_bt

#endif  // LEAF_SETTINGS_HPP_
