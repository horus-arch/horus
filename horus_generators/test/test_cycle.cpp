/**
 * @file test_cycle.cpp
 * @brief The cycle: how it counts, and that it never ends inside a stride.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "horus_generators/cycle.hpp"

using horus_generators::Cycle;

/** A cycle of 2 s that is joined in 1 s. @return It, started. */
Cycle cycle()
{
  Cycle cycle;
  cycle.configure(2.0, 1.0);
  return cycle;
}

TEST(CycleTest, RepeatsWithoutEnd)
{
  auto walk = cycle();
  walk.update(1.0);
  EXPECT_DOUBLE_EQ(walk.phase(), 0.5);
  EXPECT_DOUBLE_EQ(walk.phase(0.5), 0.0);
  EXPECT_DOUBLE_EQ(walk.progress(), 0.5);
  walk.update(200.0);
  EXPECT_DOUBLE_EQ(walk.phase(), 0.5);
  EXPECT_FALSE(walk.finished());
}

TEST(CycleTest, JoinsWithoutAKink)
{
  auto walk = cycle();
  EXPECT_DOUBLE_EQ(walk.joined(), 0.0);
  walk.update(0.01);
  EXPECT_LT(walk.joined(), 0.001);
  walk.update(0.49);
  EXPECT_DOUBLE_EQ(walk.joined(), 0.5);
  walk.update(5.0);
  EXPECT_DOUBLE_EQ(walk.joined(), 1.0);
}

TEST(CycleTest, EndsExactlyAfterTheCyclesThatWereAsked)
{
  auto walk = cycle();
  walk.setCycles(3.0);
  for (int step = 0; step < 599; ++step) {
    walk.update(0.01);
  }
  EXPECT_FALSE(walk.finished());
  EXPECT_NEAR(walk.progress(), 5.99 / 6.0, 1e-9);
  walk.update(0.7); /* a long step does not go beyond the end */
  EXPECT_TRUE(walk.finished());
  EXPECT_DOUBLE_EQ(walk.phase(), 0.0);
  EXPECT_DOUBLE_EQ(walk.progress(), 1.0);
  walk.start(); /* the number is of one run */
  walk.update(100.0);
  EXPECT_FALSE(walk.finished());
}

TEST(CycleTest, CompletesTheStrideWhenItIsAskedToEnd)
{
  auto walk = cycle();
  walk.update(2.5);
  walk.finish();
  walk.update(1.0);
  EXPECT_FALSE(walk.finished());
  walk.update(0.5);
  EXPECT_TRUE(walk.finished());
  auto last = cycle();
  last.setCycles(2.0);
  last.update(3.0);
  last.setCycles(1.0); /* fewer than it has begun */
  EXPECT_FALSE(last.finished());
  last.update(1.0);
  EXPECT_TRUE(last.finished());
}

TEST(CycleTest, AskedToEndBeforeItMovedItIsOver)
{
  auto walk = cycle();
  walk.finish();
  EXPECT_TRUE(walk.finished());
}

TEST(CycleTest, HasNoEndAgainWithZero)
{
  auto walk = cycle();
  walk.setCycles(1.0);
  walk.update(1.0);
  walk.setCycles(0.0);
  walk.update(10.0);
  EXPECT_FALSE(walk.finished());
}

TEST(CycleTest, RefusesAPartOfACycle)
{
  auto walk = cycle();
  for (const double wrong : {0.5, -1.0, std::nan(""), HUGE_VAL}) {
    EXPECT_THROW(walk.setCycles(wrong), std::invalid_argument);
  }
  EXPECT_NO_THROW(Cycle::check(12.0));
}
