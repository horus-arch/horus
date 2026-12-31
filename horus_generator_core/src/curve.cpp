/**
 * @file curve.cpp
 * @brief Implementation of Curve.
 */

#include "horus_generator_core/curve.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace horus_generator_core
{

namespace
{

/**
 * @brief Slope at a point that keeps the curve between its neighbours.
 * @param h0  Time from the point before.
 * @param h1  Time to the point after.
 * @param d0  Slope of the line from the point before.
 * @param d1  Slope of the line to the point after.
 * @return Zero at a peak or a valley, else a mean of both slopes that is never too steep.
 */
double slopeBetween(double h0, double h1, double d0, double d1)
{
  if (d0 * d1 <= 0.0) {
    return 0.0;
  }
  const double w0 = 2.0 * h1 + h0;
  const double w1 = h1 + 2.0 * h0;
  return (w0 + w1) / (w0 / d0 + w1 / d1);
}

}  // namespace

Curve::Curve(std::vector<double> times, std::vector<double> values)
: times_(std::move(times)), values_(std::move(values)), slopes_(times_.size(), 0.0)
{
  check();
  for (std::size_t i = 1; i + 1 < times_.size(); ++i) {
    const double h0 = times_[i] - times_[i - 1];
    const double h1 = times_[i + 1] - times_[i];
    slopes_[i] =
      slopeBetween(h0, h1, (values_[i] - values_[i - 1]) / h0, (values_[i + 1] - values_[i]) / h1);
  }
}

Curve::Curve(std::vector<double> times, std::vector<double> values, std::vector<double> slopes)
: times_(std::move(times)), values_(std::move(values)), slopes_(std::move(slopes))
{
  check();
}

Curve Curve::cycle(const std::vector<double> & values)
{
  const std::size_t n = values.size();
  if (n < 3) {
    throw std::invalid_argument("a cycle needs at least 3 values");
  }
  const double h = 1.0 / static_cast<double>(n);
  std::vector<double> times, points, slopes;
  for (std::size_t i = 0; i <= n; ++i) {
    const double before = values[(i + n - 1) % n];
    const double here = values[i % n];
    const double after = values[(i + 1) % n];
    times.push_back(static_cast<double>(i) * h);
    points.push_back(here);
    slopes.push_back(slopeBetween(h, h, (here - before) / h, (after - here) / h));
  }
  return Curve(std::move(times), std::move(points), std::move(slopes));
}

double Curve::value(double time) const
{
  if (time <= times_.front()) {
    return values_.front();
  }
  if (time >= times_.back()) {
    return values_.back();
  }
  const auto after = std::upper_bound(times_.begin(), times_.end(), time);
  const auto i = static_cast<std::size_t>(after - times_.begin()) - 1;
  const double h = times_[i + 1] - times_[i];
  const double s = (time - times_[i]) / h;
  const double r = 1.0 - s;
  return r * r * ((1.0 + 2.0 * s) * values_[i] + s * h * slopes_[i]) +
         s * s * ((3.0 - 2.0 * s) * values_[i + 1] - r * h * slopes_[i + 1]);
}

void Curve::check() const
{
  if (times_.size() < 2 || values_.size() != times_.size() || slopes_.size() != times_.size()) {
    throw std::invalid_argument("a curve needs at least 2 points, with one value per time");
  }
  for (std::size_t i = 0; i < times_.size(); ++i) {
    if (!std::isfinite(times_[i]) || !std::isfinite(values_[i]) || !std::isfinite(slopes_[i])) {
      throw std::invalid_argument("a point of the curve is not a finite number");
    }
    if (i > 0 && times_[i] <= times_[i - 1]) {
      throw std::invalid_argument("the times of a curve must increase");
    }
  }
}

}  // namespace horus_generator_core
