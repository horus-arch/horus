/**
 * @file calibration_monitor.cpp
 * @brief Implementation of CalibrationMonitor.
 */

#include "horus_supervisor/calibration_monitor.hpp"

#include <algorithm>

namespace horus_supervisor
{

namespace
{
constexpr double kSilent = 3.0; /**< a node that said nothing for this time is not there [s] */

/**
 * @brief The node that calibrates a device.
 * @param device  Name of the device.
 * @return For example "/devices/exo/calibration".
 */
std::string nodeOf(const std::string & device)
{
  return "/devices/" + device + "/calibration";
}
}  // namespace

void CalibrationMonitor::report(
  const std::string & node, const std::vector<std::string> & names,
  const std::vector<CalibrationUnit> & units, double now, const std::string & subject,
  const std::string & unkept)
{
  reports_[node] = {names, units, now, subject, unkept};
}

std::string CalibrationMonitor::unknown(const std::string & name, double now) const
{
  const auto slash = name.rfind('/');
  const auto report = reports_.find(name.substr(0, slash));
  if (report == reports_.end() || now - report->second.time > kSilent) {
    return name.substr(0, slash) + " does not say its calibrations";
  }
  const auto & names = report->second.names;
  const auto calibration = name.substr(slash + 1);
  return std::find(names.begin(), names.end(), calibration) == names.end()
           ? report->first + " has no calibration '" + calibration + "'"
           : "";
}

std::string CalibrationMonitor::wrong(const std::string & need)
{
  const auto slash = need.rfind('/');
  if (need.empty() || need.front() != '/' || slash == 0 || slash + 1 == need.size()) {
    return "'" + need + "' is not <node>/<calibration>, such as /human/emg/mvc";
  }
  return "";
}

std::string CalibrationMonitor::missing(const std::vector<std::string> & needs, double now) const
{
  std::string text;
  const auto add = [&text](const std::string & problem) {
    text += (text.empty() ? "" : "; ") + problem;
  };
  for (const auto & need : needs) {
    const auto slash = need.rfind('/');
    const std::string node = need.substr(0, slash);
    const std::string calibration = need.substr(slash + 1);
    const auto report = reports_.find(node);
    if (report == reports_.end() || now - report->second.time > kSilent) {
      add(node + " does not say its calibrations");
      continue;
    }
    std::string open;
    bool any = false;
    for (const auto & one : report->second.units) {
      if (one.calibration != calibration) {
        continue;
      }
      any = true;
      if (!one.calibrated) {
        open += (open.empty() ? "" : ", ") + one.unit;
      }
    }
    if (!any) {
      add(node + " has no unit of the calibration '" + calibration + "' yet");
    } else if (!open.empty()) {
      add("not calibrated: " + node + " " + calibration + " " + open);
    }
  }
  return text;
}

std::string CalibrationMonitor::againstLimits(
  const std::string & device, const std::optional<std::string> & subject, double now) const
{
  const auto found = reports_.find(nodeOf(device));
  if (found == reports_.end()) {
    return device + ": its calibration node says nothing: the subject may have limits";
  }
  const auto & report = found->second;
  if (now - report.time > kSilent) {
    return device +
           ": its calibration node is silent: nobody knows which limits of the subject it keeps";
  }
  if (subject && *subject != report.subject) {
    const auto who = [](const std::string & name) { return name.empty() ? "nobody" : name; };
    return device + ": it still has the calibrations and limits of " + who(report.subject) +
           ", not of " + who(*subject);
  }
  if (!report.unkept.empty()) {
    return device + ": " + report.unkept;
  }
  std::string open;
  for (const auto & one : report.units) {
    if (one.limits && !one.applied) {
      open += (open.empty() ? "" : ", ") + one.unit + " (" + one.calibration + ")";
    }
  }
  return open.empty()
           ? ""
           : device + ": its safety controller has not taken the limits of the subject: " + open;
}

std::vector<std::string> CalibrationMonitor::withoutLimit(const std::string & device) const
{
  std::vector<std::string> lines;
  if (const auto found = reports_.find(nodeOf(device)); found != reports_.end()) {
    for (const auto & one : found->second.units) {
      if (one.limits && one.applied && !one.calibrated) {
        lines.push_back(
          device + ": the subject has no measured limit for " + one.unit + " (" + one.calibration +
          "): a normal one counts, or the full range of the device");
      }
    }
  }
  return lines;
}

}  // namespace horus_supervisor
