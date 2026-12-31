/**
 * @file test_reference_interfaces.cpp
 * @brief What controllers above the safety controller write: how long a value counts, and when one is silent.
 */

#include <gtest/gtest.h>

#include <cmath>

#include "horus_control/safety_controller/reference_interfaces.hpp"

using horus_control::ReferenceInterfaces;

/** @brief Two commands, and a controller above that may be silent for 0.1 s. */
class ReferenceInterfacesTest : public ::testing::Test
{
protected:
  /** @brief A movement begins. */
  void SetUp() override
  {
    references_.configure(2, 0.1);
    interfaces_ = references_.offer("safety_controller", {"knee/position", "hip/position"});
    references_.start();
  }

  ReferenceInterfaces references_;                                    /**< what is tested */
  std::vector<ReferenceInterfaces::Interface::SharedPtr> interfaces_; /**< of knee and hip */
};

TEST_F(ReferenceInterfacesTest, NobodyWhoNeverWroteIsSilent)
{
  EXPECT_EQ(interfaces_[1]->get_name(), "safety_controller/hip/position");
  for (int i = 0; i < 100; ++i) {
    EXPECT_FALSE(references_.read(0.01));
  }
  EXPECT_TRUE(std::isnan(references_.value(0)));
}

TEST_F(ReferenceInterfacesTest, AValueCountsUntilTheNextOne)
{
  (void)interfaces_[0]->set_value(0.4);
  EXPECT_FALSE(references_.read(0.0));
  references_.clear(); /* the end of a cycle: the same value is not taken twice */
  EXPECT_FALSE(references_.read(0.08));
  EXPECT_DOUBLE_EQ(references_.value(0), 0.4);
  EXPECT_TRUE(std::isnan(references_.value(1)));
  (void)interfaces_[0]->set_value(0.5);
  EXPECT_FALSE(references_.read(0.08)); /* it is new again */
  EXPECT_DOUBLE_EQ(references_.value(0), 0.5);
}

TEST_F(ReferenceInterfacesTest, OneThatWroteAndWentSilentIsNamed)
{
  (void)interfaces_[1]->set_value(0.2);
  EXPECT_FALSE(references_.read(0.0));
  references_.clear();
  EXPECT_FALSE(references_.read(0.1));
  EXPECT_EQ(references_.read(0.01), 1U);
}

TEST_F(ReferenceInterfacesTest, AMovementDoesNotGetAValueOfTheOneBefore)
{
  (void)interfaces_[0]->set_value(0.4);
  EXPECT_FALSE(references_.read(0.0));
  references_.clear();
  references_.start();
  EXPECT_FALSE(references_.read(1.0));
  EXPECT_TRUE(std::isnan(references_.value(0)));
}

TEST_F(ReferenceInterfacesTest, SaysWhichCommandOneGives)
{
  EXPECT_FALSE(references_.given());
  (void)interfaces_[1]->set_value(0.2);
  EXPECT_FALSE(references_.read(0.0));
  references_.clear();
  EXPECT_EQ(references_.given(), 1U); /* also in a cycle without a new value */
  references_.start();
  EXPECT_FALSE(references_.given());
}
