/**
 * @file source_monitor.hpp
 * @brief Which sources of /diagnostics have a problem, and how bad it is.
 *
 * A source says how it is. It does not know whether the session needs it: that is what `critical` says. No ROS
 * and no clock here: the time is given.
 */

#ifndef HORUS_SUPERVISOR__SOURCE_MONITOR_HPP_
#define HORUS_SUPERVISOR__SOURCE_MONITOR_HPP_

#include <map>
#include <set>
#include <string>
#include <vector>

namespace horus_supervisor
{

/** @brief How a source is, as in diagnostic_msgs/DiagnosticStatus. */
enum class Level
{
  OK = 0,    /**< fine */
  WARN = 1,  /**< something to know */
  ERROR = 2, /**< it does not work */
  STALE = 3  /**< its data is old */
};

/** @brief The problems now, as text for people. */
struct Problems
{
  std::vector<std::string> faults; /**< critical sources with an error, or silent */
  std::vector<std::string>
    waiting; /**< critical sources that have not reported yet, or are stopped on purpose */
  std::vector<std::string>
    warnings; /**< other sources with a problem, and warnings of critical ones */
};

/**
 * @brief Remembers the last report of every source.
 *
 * A node that the operator stops is no fault. As long as one is stopped and nothing moves, the critical sources that
 * are not of a device are only waited for: the node itself, and those that live on its data. Each is waited for until
 * it works again. During a motion they are faults, as always.
 */
class SourceMonitor
{
public:
  /**
   * @brief Say what matters.
   * @param critical  Names of the sources that the session needs.
   * @param timeout   A source that says nothing for this time is silent [s].
   */
  void configure(const std::vector<std::string> & critical, double timeout);

  /**
   * @brief A source reported.
   * @param name     Its name.
   * @param level    How it is.
   * @param message  What it says.
   * @param now      Time of arrival [s].
   */
  void report(const std::string & name, Level level, const std::string & message, double now);

  /**
   * @brief Say which nodes the operator stopped. To be said again within the timeout, or it no longer counts.
   * @param nodes  Their names, none when nothing is stopped.
   * @param now    The time [s].
   */
  void stopped(const std::vector<std::string> & nodes, double now);

  /**
   * @brief Sort the problems.
   * @param now     The time [s].
   * @param ignore  Beginnings of names whose sources are left out, e.g. "/devices/exo/" for a device that is
   *                switched off.
   * @param moving  Whether devices may move now: then nothing is only waited for because it was stopped.
   * @return The problems now.
   */
  [[nodiscard]] Problems check(
    double now, const std::vector<std::string> & ignore = {}, bool moving = false) const;

private:
  /** @brief Last report of a source. */
  struct Report
  {
    Level level{Level::OK}; /**< how it was */
    std::string message;    /**< what it said */
    double time{0.0};       /**< when [s] */
  };

  /**
   * @brief Whether the operator stopped a node.
   * @param name  Its name.
   * @param now   The time [s].
   * @return False also when nobody has said so for too long.
   */
  [[nodiscard]] bool isStopped(const std::string & name, double now) const;

  std::vector<std::string> critical_;     /**< names */
  double timeout_{2.0};                   /**< [s] */
  std::map<std::string, Report> reports_; /**< by name */
  std::set<std::string> stopped_;         /**< nodes that the operator stopped */
  double stopped_at_{0.0};                /**< when that was said last [s] */
  std::set<std::string> excused_; /**< critical sources that are waited for until they work again */
};

}  // namespace horus_supervisor

#endif  // HORUS_SUPERVISOR__SOURCE_MONITOR_HPP_
