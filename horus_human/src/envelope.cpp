/**
 * @file envelope.cpp
 * @brief Implementation of Envelope and of its filters.
 */

#include "horus_human/envelope.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace horus_human
{

namespace
{

constexpr double kMainsWidth = 4.0; /**< of what is taken away around the mains [Hz] */
constexpr double kSameRate = 0.01;  /**< change of the rate that is none, as a part of it */

}  // namespace

/* -- The filters ------------------------------------------------------------------------------- */

Filter Filter::highPass(double frequency, double rate)
{
  /* The Butterworth filter of second order, made digital with the bilinear transform. */
  const double turn = 2.0 * M_PI * frequency / rate;
  const double alpha = std::sin(turn) / std::sqrt(2.0);
  const double scale = 1.0 / (1.0 + alpha);
  Filter filter;
  filter.b0_ = filter.b2_ = scale * (1.0 + std::cos(turn)) / 2.0;
  filter.b1_ = -2.0 * filter.b0_;
  filter.a1_ = -2.0 * scale * std::cos(turn);
  filter.a2_ = scale * (1.0 - alpha);
  return filter;
}

Filter Filter::notch(double frequency, double width, double rate)
{
  const double turn = 2.0 * M_PI * frequency / rate;
  const double alpha = std::sin(turn) * width / (2.0 * frequency);
  const double scale = 1.0 / (1.0 + alpha);
  Filter filter;
  filter.b0_ = filter.b2_ = scale;
  filter.b1_ = filter.a1_ = -2.0 * scale * std::cos(turn);
  filter.a2_ = scale * (1.0 - alpha);
  return filter;
}

double Filter::settle(double level)
{
  const double out = level * (b0_ + b1_ + b2_) / (1.0 + a1_ + a2_);
  z2_ = b2_ * level - a2_ * out;
  z1_ = b1_ * level - a1_ * out + z2_;
  return out;
}

double Filter::update(double sample)
{
  const double out = b0_ * sample + z1_;
  z1_ = b1_ * sample - a1_ * out + z2_;
  z2_ = b2_ * sample - a2_ * out;
  return out;
}

/* -- The envelope ------------------------------------------------------------------------------ */

Envelope::Envelope(double window, double high_pass, double mains)
: window_(window), high_pass_(high_pass), mains_(mains)
{
}

bool Envelope::start(const std::vector<float> & voltage, std::size_t first)
{
  squares_.clear();
  sum_ = 0.0;
  /* The mean, not one sample: the peak of an oscillation would come out as a step. */
  double total = 0.0;
  std::size_t numbers = 0;
  for (std::size_t i = first; i < voltage.size(); ++i) {
    if (std::isfinite(voltage[i])) {
      total += voltage[i];
      ++numbers;
    }
  }
  if (numbers == 0) {
    return false;
  }
  double level = total / static_cast<double>(numbers);
  for (auto & filter : filters_) {
    level = filter.settle(level);
  }
  return true;
}

std::vector<double> Envelope::update(const std::vector<float> & voltage, double rate)
{
  std::vector<double> envelope;
  if (voltage.empty() || !(rate > 2.0 * std::max(high_pass_, mains_))) {
    return envelope;
  }
  if (std::fabs(rate - rate_) > kSameRate * rate_) {
    rate_ = rate;
    length_ = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(window_ * rate)));
    filters_.clear();
    if (high_pass_ > 0.0) {
      filters_.push_back(Filter::highPass(high_pass_, rate));
    }
    if (mains_ > 0.0) {
      filters_.push_back(Filter::notch(mains_, kMainsWidth, rate));
    }
    started_ = false;
    missing_ = 0;
  }
  started_ = started_ || start(voltage, 0);
  envelope.reserve(voltage.size());
  for (std::size_t i = 0; i < voltage.size(); ++i) {
    if (!started_ || !std::isfinite(voltage[i])) {
      /* Left out, as it would spoil the filters and the sum for good. The envelope stays as it is, but only for the
       * time of its window: after that it would say that a muscle works which nobody measures any more. */
      ++missing_;
      envelope.push_back(
        started_ && missing_ < length_
          ? std::sqrt(std::max(0.0, sum_ / static_cast<double>(length_)))
          : std::numeric_limits<double>::quiet_NaN());
      continue;
    }
    if (missing_ >= length_) { /* the signal is back: what was before the gap is over */
      start(voltage, i);
    }
    missing_ = 0;
    double value = voltage[i];
    for (auto & filter : filters_) {
      value = filter.update(value);
    }
    squares_.push_back(value * value);
    sum_ += squares_.back();
    if (squares_.size() > length_) {
      sum_ -= squares_.front();
      squares_.pop_front();
    }
    /* Divided by the whole window: at the start the envelope rises, it does not jump. */
    envelope.push_back(std::sqrt(std::max(0.0, sum_ / static_cast<double>(length_))));
  }
  return envelope;
}

}  // namespace horus_human
