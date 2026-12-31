/**
 * @file test_envelope.cpp
 * @brief The envelope: it gives the strength of an oscillation, whatever its offset and however it is cut
 *        into messages.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "horus_human/envelope.hpp"

using horus_human::Envelope;

namespace
{

constexpr double kRate = 1000.0;    /**< of the samples [Hz] */
constexpr double kHighPass = 20.0;  /**< of the filter [Hz] */
constexpr double kFrequency = 80.0; /**< of the oscillation [Hz]: the window holds whole periods */

/**
 * @brief Samples of a sine.
 * @param amplitude  Of the sine [V].
 * @param offset     Added to it [V].
 * @param first      Index of the first sample.
 * @param count      How many.
 * @return The samples.
 */
std::vector<float> sine(double amplitude, double offset, int first, int count)
{
  std::vector<float> samples;
  for (int i = first; i < first + count; ++i) {
    samples.push_back(
      static_cast<float>(offset + amplitude * std::sin(2.0 * M_PI * kFrequency * i / kRate)));
  }
  return samples;
}

}  // namespace

TEST(Envelope, LeavesOutASampleThatIsNotANumber)
{
  Envelope clean(0.1, kHighPass, 0.0);
  Envelope broken(0.1, kHighPass, 0.0);
  auto samples = sine(2.0, 0.0, 0, 3000);
  const auto expected = clean.update(samples, kRate);
  samples.insert(samples.begin() + 1500, std::nanf(""));
  samples.insert(samples.begin() + 2000, INFINITY);
  samples.insert(
    samples.begin(), std::nanf("")); /* also the first one, from which the offset starts */
  const auto out = broken.update(samples, kRate);
  ASSERT_EQ(out.size(), samples.size());
  EXPECT_TRUE(
    std::all_of(out.begin(), out.end(), [](double value) { return std::isfinite(value); }));
  EXPECT_NEAR(out.back(), expected.back(), 1e-3); /* the same as without them */
}

TEST(Envelope, EndsWhenTheSignalDoesAndComesBackWithIt)
{
  Envelope envelope(0.1, kHighPass, 0.0);
  envelope.update(sine(2.0, 0.0, 0, 3000), kRate);
  const std::vector<float> nothing(150, std::nanf("")); /* an electrode that fell off */
  const auto gap = envelope.update(nothing, kRate);
  EXPECT_TRUE(std::isfinite(gap[98])); /* a short gap is bridged */
  EXPECT_TRUE(std::isnan(gap[99]));    /* after its window it knows nothing any more */
  EXPECT_TRUE(std::isnan(gap.back()));
  const auto back = envelope.update(sine(1.0, 3.0, 0, 5000), kRate); /* and a new electrode */
  EXPECT_TRUE(std::isfinite(back.front()));
  EXPECT_NEAR(back.back(), 1.0 / std::sqrt(2.0), 0.03);
}

TEST(Envelope, OfASineIsItsRootMeanSquare)
{
  Envelope envelope(0.1, kHighPass, 0.0);
  const auto out = envelope.update(sine(2.0, 0.0, 0, 3000), kRate);
  ASSERT_EQ(out.size(), 3000U);
  EXPECT_NEAR(out.back(), 2.0 / std::sqrt(2.0), 0.01);
}

TEST(Envelope, DoesNotDependOnTheOffset)
{
  Envelope envelope(0.1, kHighPass, 0.0);
  const auto out = envelope.update(sine(2.0, 5.0, 0, 5000), kRate);
  EXPECT_NEAR(out.back(), 2.0 / std::sqrt(2.0), 0.02);
}

TEST(Envelope, IsTheSameHoweverTheSamplesAreCut)
{
  Envelope whole(0.1, kHighPass, 0.0);
  Envelope cut(0.1, kHighPass, 0.0);
  const auto expected = whole.update(sine(1.0, 0.0, 0, 2000), kRate);
  double last = 0.0;
  for (int first = 0; first < 2000; first += 20) {
    last = cut.update(sine(1.0, 0.0, first, 20), kRate).back();
  }
  EXPECT_NEAR(last, expected.back(), 1e-3);
}

TEST(Envelope, RisesFromZeroAndFollowsTheStrength)
{
  Envelope envelope(0.1, kHighPass, 0.0);
  const auto start = envelope.update(sine(1.0, 0.0, 0, 20), kRate);
  EXPECT_LT(start.back(), 0.5); /* the window is not full yet */
  envelope.update(sine(1.0, 0.0, 20, 2000), kRate);
  const auto half = envelope.update(sine(0.5, 0.0, 2020, 1000), kRate);
  EXPECT_NEAR(half.back(), 0.5 / std::sqrt(2.0), 0.01);
}

TEST(Envelope, NeedsARate)
{
  Envelope envelope(0.1, kHighPass, 0.0);
  EXPECT_TRUE(envelope.update({1.0F, 2.0F}, 0.0).empty());
  EXPECT_TRUE(envelope.update({}, kRate).empty());
}

TEST(Envelope, LeavesOutTheMovementOfTheCable)
{
  /* 20 uV of muscle under a cable that swings 0.5 mV, twice per second */
  Envelope envelope(0.1, kHighPass, 0.0);
  auto samples = sine(20e-6 * std::sqrt(2.0), 0.0, 0, 5000);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    samples[i] += static_cast<float>(0.5e-3 * std::sin(2.0 * M_PI * 2.0 * i / kRate));
  }
  const auto out = envelope.update(samples, kRate);
  EXPECT_NEAR(
    *std::max_element(out.begin() + 1000, out.end()), 20e-6,
    2e-6); /* the cable alone would give up to 470 uV */
}

TEST(Envelope, LeavesOutTheMainsWhenAsked)
{
  const auto muscle = sine(1.0, 0.0, 0, 5000);
  auto samples = muscle;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    samples[i] += static_cast<float>(2.0 * std::sin(2.0 * M_PI * 50.0 * i / kRate));
  }
  Envelope with(0.1, kHighPass, 50.0);
  Envelope without(0.1, kHighPass, 0.0);
  EXPECT_NEAR(with.update(samples, kRate).back(), 1.0 / std::sqrt(2.0), 0.03);
  EXPECT_GT(without.update(samples, kRate).back(), 1.5);
}

TEST(Envelope, DoesNotStartWithAPeak)
{
  /* The highest value of a calibration is the maximum of the muscle: an offset must not be it. */
  Envelope envelope(0.1, kHighPass, 0.0);
  const auto first = envelope.update(sine(0.001, 1.5, 0, 1000), kRate);
  EXPECT_LT(*std::max_element(first.begin(), first.end()), 0.0012 / std::sqrt(2.0));
  envelope.update(std::vector<float>(200, std::nanf("")), kRate);
  const auto again = envelope.update(sine(0.001, -0.7, 0, 1000), kRate); /* after a gap too */
  EXPECT_LT(*std::max_element(again.begin(), again.end()), 0.0012 / std::sqrt(2.0));
}

TEST(Envelope, GoesOnWhenTheRateIsNotExact)
{
  /* A driver that measures its rate gives another one with every message. */
  Envelope envelope(0.1, kHighPass, 0.0);
  std::vector<double> out;
  for (int first = 0; first < 2000; first += 20) {
    out = envelope.update(sine(1.0, 0.0, first, 20), first % 40 == 0 ? kRate : kRate + 0.01);
  }
  EXPECT_NEAR(out.back(), 1.0 / std::sqrt(2.0), 0.01);
}

TEST(Envelope, NeedsARateThatHoldsTheFilters)
{
  Envelope envelope(0.1, kHighPass, 50.0);
  EXPECT_TRUE(envelope.update(sine(1.0, 0.0, 0, 20), 90.0).empty()); /* the mains are not in it */
}
