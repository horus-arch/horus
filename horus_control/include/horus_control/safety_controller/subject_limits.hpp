/**
 * @file subject_limits.hpp
 * @brief The least and the most that the subject takes of each command, which the calibration of the device sets.
 *
 * They are parameters of the safety controller. The thread of its node checks and takes them, and the control loop reads
 * them at any time without waiting.
 */

#ifndef HORUS_CONTROL__SAFETY_CONTROLLER__SUBJECT_LIMITS_HPP_
#define HORUS_CONTROL__SAFETY_CONTROLLER__SUBJECT_LIMITS_HPP_

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/parameter.hpp"

namespace horus_control
{

constexpr char kSubjectMax[] = "subject_max"; /**< the parameter of a command for the most */
constexpr char kSubjectMin[] = "subject_min"; /**< the parameter of a command for the least */

/** @brief The limits of the subject, each at a fixed place. */
class SubjectLimits
{
public:
  /** @brief One place: a command, or the position of a joint that is only watched. */
  struct Place
  {
    std::string name;    /**< `<name>/<interface>` */
    double lowest{0.0};  /**< a limit of the subject is at least this */
    double highest{0.0}; /**< and at most this */
    double min{0.0};     /**< the least that the subject takes at first; NaN: none */
    double max{0.0};     /**< the most that the subject takes at first; NaN: none */
    std::vector<double>
      numbers{}; /**< what the command gets on a stop, or while it rests: they stay in the range */
  };

  /**
   * @brief Set the places, once, before anything else is called.
   * @param places  In the order in which the control loop asks for them.
   */
  void configure(const std::vector<Place> & places);

  /**
   * @brief Find a place.
   * @param name  `<name>/<interface>`.
   * @return Its number. When there is none of that name, one more place, which never has a limit.
   */
  [[nodiscard]] std::size_t find(const std::string & name) const;

  /**
   * @brief Refuse limits that are not in the range of their command, for example because of a wrong unit, or whose least
   *        is above their most. A pair is checked together when it is set at once.
   * @param parameters  What is to be set. Those that are no limit of the subject are left alone.
   * @return Why they are refused, empty when they are not.
   */
  [[nodiscard]] std::string check(const std::vector<rclcpp::Parameter> & parameters) const;

  /**
   * @brief Give the control loop the limits that were set.
   * @param parameters  What was set, after check().
   */
  void take(const std::vector<rclcpp::Parameter> & parameters);

  /**
   * @brief The least that the subject takes. For the control loop.
   * @param place  Its number.
   * @return In the unit of the command; NaN: no limit.
   */
  [[nodiscard]] double min(std::size_t place) const
  {
    return min_[place].load(std::memory_order_relaxed);
  }

  /**
   * @brief The most that the subject takes. For the control loop.
   * @param place  Its number.
   * @return In the unit of the command; NaN: no limit.
   */
  [[nodiscard]] double max(std::size_t place) const
  {
    return max_[place].load(std::memory_order_relaxed);
  }

private:
  std::vector<Place> places_;                  /**< fixed after configure() */
  std::unique_ptr<std::atomic<double>[]> min_; /**< the least, of each place and of the one more */
  std::unique_ptr<std::atomic<double>[]> max_; /**< the most, of each place and of the one more */
};

}  // namespace horus_control

#endif  // HORUS_CONTROL__SAFETY_CONTROLLER__SUBJECT_LIMITS_HPP_
