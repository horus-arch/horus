/**
 * @file calibration_storage.hpp
 * @brief The calibration files of each subject.
 *
 *     <root>/subjects/<subject>/calibrations/<node>/<calibration>/<unit>/<time>.yaml
 *
 * Every save is a new file, so the older results stay. The newest one is used, unless an older one was chosen:
 * that choice is kept in the folder of the unit, in the file `in_use`, until the next save. A file is named
 * relative to the root, so that the data folder can be moved. Nothing here knows ROS.
 */

#ifndef HORUS_CALIBRATION_CORE__CALIBRATION_STORAGE_HPP_
#define HORUS_CALIBRATION_CORE__CALIBRATION_STORAGE_HPP_

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "yaml-cpp/yaml.h"

namespace horus_calibration_core
{

/** @brief Writes, finds and reads the calibration files below one data folder. */
class CalibrationStorage
{
public:
  /**
   * @brief Use a data folder.
   * @param root  The folder; a `~` at its start is the home folder.
   */
  explicit CalibrationStorage(const std::string & root);

  /**
   * @brief Whether a name can be a folder: letters, digits, "_" and "-". The rule of the session for a subject.
   * @param name  A subject, a calibration or a unit.
   * @return True when it can.
   */
  static bool valid(const std::string & name);

  /**
   * @brief Write a result into a new file.
   * @param subject      The subject.
   * @param node         Full name of the node, e.g. /human/emg.
   * @param calibration  Name of the calibration.
   * @param unit         The unit.
   * @param plugin       The plugin that calculated it.
   * @param result       What it calculated.
   * @param start        Which start of its sensor the samples are from, empty when it is not known.
   * @param limits       Whether it is a limit of the subject.
   * @return The file, relative to the root.
   * @throws std::runtime_error when a name cannot be a folder, or the file cannot be written.
   */
  [[nodiscard]] std::string save(
    const std::string & subject, const std::string & node, const std::string & calibration,
    const std::string & unit, const std::string & plugin, const YAML::Node & result,
    const std::string & start = "", bool limits = false) const;

  /**
   * @brief Find the calibrations of a node with which limits of a subject were saved.
   * @param subject  The subject.
   * @param node     Full name of the node.
   * @return Their names.
   */
  [[nodiscard]] std::vector<std::string> limits(
    const std::string & subject, const std::string & node) const;

  /**
   * @brief List the files of a unit.
   * @param subject      The subject.
   * @param node         Full name of the node.
   * @param calibration  Name of the calibration.
   * @param unit         The unit.
   * @return The files, relative to the root, the newest first.
   */
  [[nodiscard]] std::vector<std::string> files(
    const std::string & subject, const std::string & node, const std::string & calibration,
    const std::string & unit) const;

  /**
   * @brief Find the file that a unit uses: the one that was chosen, or else the newest.
   * @param subject      The subject.
   * @param node         Full name of the node.
   * @param calibration  Name of the calibration.
   * @param unit         The unit.
   * @return The file, relative to the root, or nothing when there is none.
   */
  [[nodiscard]] std::optional<std::string> used(
    const std::string & subject, const std::string & node, const std::string & calibration,
    const std::string & unit) const;

  /**
   * @brief Choose the file that its unit uses from now on, until the next save.
   * @param file  A file of a unit, relative to the root.
   * @throws std::runtime_error when the choice cannot be written.
   */
  void choose(const std::string & file) const;

  /**
   * @brief Read a file.
   * @param file  Relative to the root.
   * @return Its content: `node`, `calibration`, `unit`, `plugin`, `time` and `result`.
   * @throws std::runtime_error when it cannot be read, or a part is missing.
   */
  [[nodiscard]] YAML::Node read(const std::string & file) const;

  /**
   * @brief The data folder.
   * @return Its full path.
   */
  [[nodiscard]] const std::filesystem::path & root() const { return root_; }

private:
  /**
   * @brief Folder of the files of a unit.
   * @param subject      The subject.
   * @param node         Full name of the node.
   * @param calibration  Name of the calibration.
   * @param unit         The unit.
   * @return The folder, relative to the root. Empty when a name cannot be a folder.
   */
  static std::filesystem::path folder(
    const std::string & subject, const std::string & node, const std::string & calibration,
    const std::string & unit);

  std::filesystem::path root_; /**< the data folder */
};

}  // namespace horus_calibration_core

#endif  // HORUS_CALIBRATION_CORE__CALIBRATION_STORAGE_HPP_
