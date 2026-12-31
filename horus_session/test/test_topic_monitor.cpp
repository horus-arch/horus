/**
 * @file test_topic_monitor.cpp
 * @brief When messages of a topic are missing in a recording.
 */
#include "gtest/gtest.h"
#include "horus_session/topic_monitor.hpp"

using horus_session::TopicMonitor;

/** @brief A topic with 100 messages per second, measured by a clock that started at 1000 s. */
class TopicMonitorTest : public ::testing::Test
{
protected:
  /**
   * @brief Send messages, one every 10 ms.
   * @param from      Time of the first [s].
   * @param to        Time after the last [s].
   * @param recorded  Whether they are recorded.
   * @param late      How much later than measured they are sent [s].
   */
  void send(double from, double to, bool recorded = true, double late = 0.0)
  {
    for (double time = from; time < to - 1e-6; time += 0.01) {
      watch.take(1000.0 + time, time + late, recorded);
    }
  }

  TopicMonitor watch; /**< of the topic */
};

TEST_F(TopicMonitorTest, NothingIsMissing)
{
  watch.begin(5.0);
  send(5.0, 7.0);
  watch.end(7.0);
  EXPECT_EQ(watch.messages(), 200u);
  EXPECT_NEAR(watch.period(), 0.01, 1e-6);
  EXPECT_NEAR(watch.gap().length, 0.01, 1e-6);
}

TEST_F(TopicMonitorTest, AGapInTheMiddle)
{
  watch.begin(5.0);
  send(5.0, 6.0);
  send(6.5, 7.0);
  watch.end(7.0);
  EXPECT_NEAR(watch.gap().length, 0.51, 1e-6);
  EXPECT_NEAR(watch.gap().at, 0.99, 1e-6);
  EXPECT_NEAR(watch.period(), 0.01, 0.002);
}

TEST_F(TopicMonitorTest, MessagesThatAreOnlyLateAreNotMissing)
{
  watch.begin(5.0);
  send(5.0, 6.0);
  send(6.0, 6.5, true, 0.5);
  send(6.5, 7.5);
  watch.end(7.5);
  EXPECT_NEAR(watch.gap().length, 0.01, 1e-6);
}

TEST_F(TopicMonitorTest, AGapAtTheStartAndAtTheEnd)
{
  send(1.0, 2.0, false);
  watch.begin(5.0);
  send(5.3, 6.0);
  watch.end(6.0);
  EXPECT_NEAR(watch.gap().length, 0.3, 1e-6);
  EXPECT_NEAR(watch.gap().at, 0.0, 1e-6);
  watch.end(8.0);
  EXPECT_NEAR(watch.gap().length, 2.01, 1e-6);
  EXPECT_NEAR(watch.gap().at, 0.99, 1e-6);
}

TEST_F(TopicMonitorTest, ATopicWithoutMessagesHasNoGap)
{
  send(1.0, 2.0, false);
  watch.begin(5.0);
  watch.end(9.0);
  EXPECT_EQ(watch.messages(), 0u);
  EXPECT_EQ(watch.gap().length, 0.0);
  EXPECT_NEAR(watch.period(), 0.01, 1e-6); /* known from before */
}

TEST_F(TopicMonitorTest, ThePeriodNeedsSomeMessages)
{
  watch.begin(5.0);
  send(5.0, 5.05);
  EXPECT_EQ(watch.period(), 0.0);
}

TEST_F(TopicMonitorTest, SeveralNodesMaySendAndAClockMayStartAgain)
{
  watch.begin(5.0);
  watch.take(10.0, 5.0, true);
  watch.take(9.9, 5.01, true); /* another node, a little behind */
  watch.take(10.02, 5.02, true);
  EXPECT_NEAR(watch.gap().length, 0.02, 1e-6);
  watch.take(0.0, 5.03, true); /* a new simulation */
  watch.take(0.5, 5.04, true);
  EXPECT_NEAR(watch.gap().length, 0.5, 1e-6);
}
