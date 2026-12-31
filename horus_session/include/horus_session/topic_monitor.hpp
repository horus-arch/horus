/**
 * @file topic_monitor.hpp
 * @brief Notices when messages of a topic are missing in a recording.
 *
 * It keeps the longest time without a message. Between two messages it takes the times at which they
 * were measured: a message that only arrives late is not missing. A plain class without ROS.
 */
#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>

namespace horus_session
{

/** @brief A time without a message. */
struct Gap
{
  double length{0.0}; /**< how long it lasts [s] */
  double at{0.0};     /**< when it begins, from the start of the recording [s] */
};

/** @brief What was seen of one topic. */
class TopicMonitor
{
public:
  /**
   * @brief Start a recording.
   * @param time  The time now [s].
   */
  void begin(double time)
  {
    begin_ = sent_ = time;
    messages_ = 0;
    gap_ = Gap{};
  }

  /**
   * @brief Take a message.
   * @param measured  When it was measured, by the clock of who measured it [s].
   * @param sent      When it was sent, by the clock of begin() and end() [s].
   * @param recorded  Whether it is in the recording. The others only show how often one comes.
   */
  void take(double measured, double sent, bool recorded)
  {
    const double step = measured_ ? std::max(0.0, measured - *measured_) : 0.0;
    if (step > 0.0) {
      /* a long step counts little: the period is the one of a topic without gaps */
      period_ = steps_ == 0 ? step : period_ + (std::min(step, 2.0 * period_) - period_) / kSmooth;
      ++steps_;
    }
    if (recorded) {
      longest(messages_ == 0 ? sent - begin_ : step);
      ++messages_;
      sent_ = sent;
    }
    /* several nodes may send on one topic; a simulation that starts again goes back by more */
    if (step > 0.0 || !measured_ || measured < *measured_ - kBack) {
      measured_ = measured;
    }
  }

  /**
   * @brief End the recording.
   * @param time  The time now [s].
   */
  void end(double time)
  {
    if (messages_ > 0) {
      longest(time - sent_);
    }
  }

  /**
   * @brief How many messages are in the recording.
   * @return Their number.
   */
  [[nodiscard]] std::uint64_t messages() const { return messages_; }

  /**
   * @brief How often a message usually comes.
   * @return The time between two [s], or 0.0 when there were too few to know it.
   */
  [[nodiscard]] double period() const { return steps_ < kKnown ? 0.0 : period_; }

  /**
   * @brief The longest time without a message, also at the start and at the end.
   * @return The gap.
   */
  [[nodiscard]] const Gap & gap() const { return gap_; }

private:
  /**
   * @brief Keep a time without a message, when it is the longest one. It began at the last message.
   * @param length  How long it was [s].
   */
  void longest(double length)
  {
    if (length > gap_.length) {
      gap_ = Gap{length, sent_ - begin_};
    }
  }

  static constexpr double kSmooth = 32.0; /**< messages over which the period is smoothed */
  static constexpr double kBack = 1.0;    /**< a time that goes back by more started again [s] */
  static constexpr std::uint64_t kKnown = 10; /**< steps after which the period is known */

  double begin_{0.0};              /**< start of the recording [s] */
  double sent_{0.0};               /**< when the last message in it was sent, first its start [s] */
  std::optional<double> measured_; /**< when the last message was measured [s] */
  double period_{0.0};             /**< smoothed time between two messages [s] */
  std::uint64_t steps_{0};         /**< steps that the period knows */
  std::uint64_t messages_{0};      /**< messages in the recording */
  Gap gap_;                        /**< the longest time without a message */
};

}  // namespace horus_session
