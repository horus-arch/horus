/**
 * @file cycle.hpp
 * @brief A cycle that repeats: where it is, how far the joints have joined it, and when it ends. Plain types, without
 *        ROS.
 */

#ifndef HORUS_GENERATORS__CYCLE_HPP_
#define HORUS_GENERATORS__CYCLE_HPP_

#include <limits>

#include "horus_generator_core/curve.hpp"

namespace horus_generators
{

/** @brief Counts cycles. It never ends inside one: a gait that ends has completed its stride. */
class Cycle
{
public:
  /**
   * @brief Set how long it takes.
   * @param period  Of one cycle [s], above zero.
   * @param join    Time from where the joints are into the cycle, which already runs [s], above zero.
   */
  void configure(double period, double join);

  /** @brief Begin the first cycle. It has no end until setCycles() or finish(). */
  void start();

  /**
   * @brief Move on in time, not beyond the end.
   * @param period  Time since the last call [s].
   */
  void update(double period);

  /**
   * @brief Refuse a wrong number of cycles.
   * @param cycles  A whole number, 0 for no end.
   * @throws std::invalid_argument when it is none.
   */
  static void check(double cycles);

  /**
   * @brief Say when it ends. Cycles that are already begun are completed.
   * @param cycles  Counted from the start; 0: it has no end.
   * @throws std::invalid_argument when it is no whole number.
   */
  void setCycles(double cycles);

  /** @brief End with the cycle that runs. */
  void finish();

  /**
   * @brief Whether it is at its end.
   * @return True from the end of the last cycle on.
   */
  [[nodiscard]] bool finished() const { return done_ >= end_; }

  /**
   * @brief Where it is.
   * @param ahead  Added to it, as a part of the cycle.
   * @return 0 to 1.
   */
  [[nodiscard]] double phase(double ahead = 0.0) const;

  /**
   * @brief How far the joints have joined the cycle.
   * @return 0 at the start and 1 when they follow it, without a kink at either end.
   */
  [[nodiscard]] double joined() const;

  /**
   * @brief How much of it is done.
   * @return 0 to 1, of all cycles when it has an end, else of the one that runs.
   */
  [[nodiscard]] double progress() const;

private:
  static constexpr double kNoEnd = std::numeric_limits<double>::infinity(); /**< it repeats */

  double period_{1.0}; /**< of one cycle [s] */
  double join_{1.0};   /**< time to join the cycle [s] */
  double done_{0.0};   /**< cycles since the start */
  double end_{kNoEnd}; /**< it ends after so many */
};

/** @brief What follows the cycle: a curve, with a phase of its own. */
struct Follower
{
  horus_generator_core::Curve curve; /**< over one cycle */
  double phase{0.0};                 /**< how much it is ahead, 0 to 1 */
  double scale{1.0};                 /**< multiplies the curve */

  /**
   * @brief Its value now.
   * @param cycle  That it follows.
   * @return In the unit of the curve.
   */
  [[nodiscard]] double value(const Cycle & cycle) const
  {
    return scale * curve.value(cycle.phase(phase));
  }

  /**
   * @brief Its value now, for a joint that joins the cycle little by little.
   * @param cycle  That it follows.
   * @param from   Where the joint was at the start.
   * @return Between `from` and the curve.
   */
  [[nodiscard]] double value(const Cycle & cycle, double from) const
  {
    return from + cycle.joined() * (value(cycle) - from);
  }
};

}  // namespace horus_generators

#endif  // HORUS_GENERATORS__CYCLE_HPP_
