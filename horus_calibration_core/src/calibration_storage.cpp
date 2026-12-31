/**
 * @file calibration_storage.cpp
 * @brief Implementation of CalibrationStorage.
 */

#include "horus_calibration_core/calibration_storage.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace horus_calibration_core
{

namespace
{

constexpr char kExtension[] = ".yaml"; /**< of a calibration file */
constexpr char kChoice[] =
  "in_use"; /**< file of a unit that names the file to use, when it is not the newest */

/**
 * @brief The time of the computer as text.
 * @param format  For the date and the seconds, as strftime reads it.
 * @param before  What stands before the milliseconds.
 * @return The text, with milliseconds.
 */
std::string timeText(const char * format, const char * before)
{
  const auto now = std::chrono::system_clock::now();
  const auto ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
  const std::time_t seconds = std::chrono::system_clock::to_time_t(now);
  std::tm local{};
  localtime_r(&seconds, &local);
  std::ostringstream text;
  text << std::put_time(&local, format) << before << std::setfill('0') << std::setw(3) << ms;
  return text.str();
}

/**
 * @brief Write a file in one step: beside it, and then renamed, so that a reader never finds half of it.
 * @param path     The file. One that is there is replaced.
 * @param content  What to write.
 * @throws std::runtime_error with the reason when it cannot be written, for example on a full disk. What was there
 *         before then stays, and nothing half-written.
 */
void write(const std::filesystem::path & path, const std::string & content)
{
  const std::string unfinished = path.string() + ".new";
  std::error_code error;
  std::ofstream out(unfinished);
  out << content;
  out.close(); /* only now everything was given to the disk, and it can say that it is full */
  if (out) {
    std::filesystem::rename(unfinished, path, error);
    if (!error) {
      return;
    }
  }
  const std::string why = error ? ": " + error.message() : ": is the disk full?";
  std::filesystem::remove(unfinished, error);
  throw std::runtime_error("cannot write " + path.string() + why);
}

}  // namespace

CalibrationStorage::CalibrationStorage(const std::string & root)
{
  /* NOLINTNEXTLINE(concurrency-mt-unsafe): nothing in HORUS writes the environment */
  const char * home = std::getenv("HOME");
  if (!root.empty() && root.front() == '~' && home != nullptr) {
    root_ = std::string(home) + root.substr(1);
  } else {
    root_ = root;
  }
}

bool CalibrationStorage::valid(const std::string & name)
{
  return !name.empty() && name.size() <= 64 &&
         std::all_of(name.begin(), name.end(), [](unsigned char c) {
           return std::isalnum(c) != 0 || c == '_' || c == '-';
         });
}

std::filesystem::path CalibrationStorage::folder(
  const std::string & subject, const std::string & node, const std::string & calibration,
  const std::string & unit)
{
  std::filesystem::path path = std::filesystem::path("subjects") / subject / "calibrations";
  std::istringstream parts(node);
  std::string part;
  std::size_t count = 0;
  while (std::getline(parts, part, '/')) { /* /human/emg becomes human/emg */
    if (part.empty()) {
      continue;
    }
    if (!valid(part)) {
      return {};
    }
    path /= part;
    ++count;
  }
  if (count == 0 || !valid(subject) || !valid(calibration) || !valid(unit)) {
    return {};
  }
  return path / calibration / unit;
}

std::string CalibrationStorage::save(
  const std::string & subject, const std::string & node, const std::string & calibration,
  const std::string & unit, const std::string & plugin, const YAML::Node & result,
  const std::string & start, bool limits) const
{
  const auto relative = folder(subject, node, calibration, unit);
  if (relative.empty()) {
    throw std::runtime_error(
      "'" + subject + "', '" + node + "', '" + calibration + "' or '" + unit +
      "' cannot name a folder: use letters, digits, \"_\" and \"-\"");
  }
  YAML::Node file;
  file["node"] = node;
  file["calibration"] = calibration;
  file["unit"] = unit;
  file["plugin"] = plugin;
  file["time"] = timeText("%Y-%m-%dT%H:%M:%S", ".");
  if (!start.empty()) {
    file["start"] = start;
  }
  if (limits) {
    file["limits"] = true;
  }
  file["result"] = result;

  std::error_code error;
  std::filesystem::create_directories(root_ / relative, error);
  const auto name = relative / (timeText("%Y-%m-%d_%H-%M-%S", "-") + kExtension);
  write(root_ / name, YAML::Dump(file) + "\n");
  std::filesystem::remove(root_ / relative / kChoice, error); /* the new result is the one to use */
  return name.string();
}

std::vector<std::string> CalibrationStorage::limits(
  const std::string & subject, const std::string & node) const
{
  std::vector<std::string> found;
  const auto any = folder(subject, node, "any", "any"); /* only for the folder of the node */
  std::error_code error;
  if (any.empty()) {
    return found;
  }
  const auto top = root_ / any.parent_path().parent_path();
  for (const auto & calibration : std::filesystem::directory_iterator(top, error)) {
    const auto name = calibration.path().filename().string();
    for (const auto & unit : std::filesystem::directory_iterator(calibration.path(), error)) {
      const auto file = used(subject, node, name, unit.path().filename().string());
      try {
        if (file && read(*file)["limits"]) {
          found.push_back(name);
          break;
        }
      } catch (const std::runtime_error &) {
        continue; /* nobody knows what it was */
      }
    }
  }
  std::sort(found.begin(), found.end());
  return found;
}

std::vector<std::string> CalibrationStorage::files(
  const std::string & subject, const std::string & node, const std::string & calibration,
  const std::string & unit) const
{
  const auto relative = folder(subject, node, calibration, unit);
  std::error_code error;
  std::vector<std::string> found;
  if (relative.empty() || !std::filesystem::is_directory(root_ / relative, error)) {
    return found;
  }
  for (const auto & entry : std::filesystem::directory_iterator(root_ / relative, error)) {
    if (entry.is_regular_file(error) && entry.path().extension() == kExtension) {
      found.push_back((relative / entry.path().filename()).string());
    }
  }
  /* The name is the time, so the last one by name is the newest. */
  std::sort(found.begin(), found.end(), std::greater<>());
  return found;
}

std::optional<std::string> CalibrationStorage::used(
  const std::string & subject, const std::string & node, const std::string & calibration,
  const std::string & unit) const
{
  const auto found = files(subject, node, calibration, unit);
  if (found.empty()) {
    return std::nullopt;
  }
  std::ifstream choice(root_ / folder(subject, node, calibration, unit) / kChoice);
  std::string chosen;
  if (
    std::getline(choice, chosen) && std::find(found.begin(), found.end(), chosen) != found.end()) {
    return chosen;
  }
  return found.front();
}

void CalibrationStorage::choose(const std::string & file) const
{
  write((root_ / file).parent_path() / kChoice, file + "\n");
}

YAML::Node CalibrationStorage::read(const std::string & file) const
{
  YAML::Node content;
  try {
    content = YAML::LoadFile((root_ / file).string());
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("cannot read " + file + ": " + e.what());
  }
  for (const char * part : {"node", "calibration", "unit", "plugin", "time", "result"}) {
    if (!content.IsMap() || !content[part]) {
      throw std::runtime_error(file + " has no '" + part + "'");
    }
  }
  return content;
}

}  // namespace horus_calibration_core
