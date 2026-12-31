/**
 * @file source_monitor.cpp
 * @brief Implementation of SourceMonitor.
 */

#include "horus_supervisor/source_monitor.hpp"

#include <algorithm>

namespace horus_supervisor
{

namespace
{
constexpr char kDevices[] =
  "/devices/"; /**< the sources of a device: a fault of one is never waited for */
}  // namespace

void SourceMonitor::configure(const std::vector<std::string> & critical, double timeout)
{
  critical_ = critical;
  timeout_ = timeout;
}

void SourceMonitor::report(
  const std::string & name, Level level, const std::string & message, double now)
{
  if (isStopped(name, now)) {
    return; /* what it says while it goes down */
  }
  reports_[name] = {level, message, now};
  const bool none = stopped_.empty() || now - stopped_at_ > timeout_;
  if (none && (level == Level::OK || level == Level::WARN)) {
    excused_.erase(name);
  }
}

void SourceMonitor::stopped(const std::vector<std::string> & nodes, double now)
{
  stopped_ = {nodes.begin(), nodes.end()};
  stopped_at_ = now;
  if (nodes.empty()) {
    return;
  }
  for (const auto & name : nodes) {
    reports_.erase(name); /* when it comes back it reports anew */
  }
  for (const auto & name : critical_) {
    if (name.rfind(kDevices, 0) != 0) {
      excused_.insert(name);
    }
  }
}

bool SourceMonitor::isStopped(const std::string & name, double now) const
{
  return stopped_.count(name) > 0 && now - stopped_at_ <= timeout_;
}

Problems SourceMonitor::check(
  double now, const std::vector<std::string> & ignore, bool moving) const
{
  const auto ignored = [&ignore](const std::string & name) {
    return std::any_of(ignore.begin(), ignore.end(), [&name](const std::string & start) {
      return name.compare(0, start.size(), start) == 0;
    });
  };
  Problems problems;
  for (const auto & name : critical_) {
    if (ignored(name)) {
      continue;
    }
    /* nothing starts to move without it, so while something moves it was there, and is lost */
    auto & problem = moving ? problems.faults : problems.waiting;
    if (isStopped(name, now)) {
      problem.push_back(name + " is stopped: start it");
    } else if (reports_.count(name) == 0) {
      problem.push_back(name + " has not reported yet");
    }
  }
  for (const auto & [name, report] : reports_) {
    if (ignored(name)) {
      continue;
    }
    const bool silent = now - report.time > timeout_ || report.level == Level::STALE;
    if (!silent && report.level == Level::OK) {
      continue;
    }
    const std::string text = name + ": " + (silent ? "silent" : report.message);
    const bool critical = std::find(critical_.begin(), critical_.end(), name) != critical_.end();
    if (critical && (silent || report.level == Level::ERROR)) {
      const bool waits = !moving && excused_.count(name) > 0;
      (waits ? problems.waiting : problems.faults).push_back(text);
    } else {
      problems.warnings.push_back(text);
    }
  }
  return problems;
}

}  // namespace horus_supervisor
