/**
 * @file curve.hpp
 * @brief A smooth curve through points, that never goes beyond them.
 *
 * A cubic between every two points (Fritsch-Carlson, also called PCHIP). Unlike a spline it does not
 * overshoot: between two points the value stays between their values, so points inside the limits of a joint
 * give a movement inside its limits.
 */

#ifndef HORUS_GENERATOR_CORE__CURVE_HPP_
#define HORUS_GENERATOR_CORE__CURVE_HPP_

#include <cstddef>
#include <vector>

namespace horus_generator_core
{

/** @brief One value over time. */
class Curve
{
public:
  /**
   * @brief A curve that passes through points.
   * @param times   Of the points, increasing [s]. The curve starts and ends slowly.
   * @param values  One per time.
   * @throws std::invalid_argument when the points are not valid.
   */
  Curve(std::vector<double> times, std::vector<double> values);

  /**
   * @brief A curve with a given slope at each point.
   * @param times   Of the points, increasing [s].
   * @param values  One per time.
   * @param slopes  One per time.
   * @throws std::invalid_argument when the points are not valid.
   */
  Curve(std::vector<double> times, std::vector<double> values, std::vector<double> slopes);

  /**
   * @brief A curve that repeats. One cycle goes from 0 to 1, and its end joins its beginning.
   * @param values  Values at equal distances over the cycle, without repeating the first one at the end.
   * @return The curve, for times from 0 to 1.
   * @throws std::invalid_argument with fewer than 3 values.
   */
  static Curve cycle(const std::vector<double> & values);

  /**
   * @brief The value at a time.
   * @param time  Before the first point it is the first value, after the last one the last value.
   * @return The value.
   */
  [[nodiscard]] double value(double time) const;

private:
  /** @brief Check the points. */
  void check() const;

  std::vector<double> times_;  /**< of the points */
  std::vector<double> values_; /**< at the points */
  std::vector<double> slopes_; /**< at the points */
};

}  // namespace horus_generator_core

#endif  // HORUS_GENERATOR_CORE__CURVE_HPP_
