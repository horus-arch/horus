/**
 * @file cycle.cpp
 * @brief Implementation of Cycle.
 */

#include "horus_generators/cycle.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace horus_generators
{

void Cycle::configure(double period, double join)
{
  period_ = period;
  join_ = join;
  start();
}

void Cycle::start()
{
  done_ = 0.0;
  end_ = kNoEnd;
}

void Cycle::update(double period)
{
  done_ = std::min(done_ + period / period_, end_);
}

void Cycle::check(double cycles)
{
  if (!std::isfinite(cycles) || cycles < 0.0 || cycles != std::floor(cycles)) {
    throw std::invalid_argument("the cycles are a whole number, and 0 is without an end");
  }
}

void Cycle::setCycles(double cycles)
{
  check(cycles);
  end_ = cycles > 0.0 ? std::max(cycles, std::ceil(done_)) : kNoEnd;
}

void Cycle::finish()
{
  end_ = std::min(end_, std::ceil(done_));
}

double Cycle::phase(double ahead) const
{
  return std::fmod(done_ + ahead, 1.0);
}

double Cycle::joined() const
{
  const double share = std::min(1.0, done_ * period_ / join_);
  return share * share * (3.0 - 2.0 * share);
}

double Cycle::progress() const
{
  if (finished()) {
    return 1.0;
  }
  return std::isfinite(end_) ? done_ / end_ : phase();
}

}  // namespace horus_generators
