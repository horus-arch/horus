/**
 * @file test_emg_mvc.cpp
 * @brief The MVC calibration: the highest value becomes 1, each muscle has its own, and a result is used only
 *        after it was loaded.
 */

#include <gtest/gtest.h>

#include "horus_human/plugins/emg_mvc.hpp"

using horus_human::EmgMvc;

TEST(EmgMvc, TheHighestValueBecomesOne)
{
  EmgMvc mvc;
  mvc.begin("right_soleus");
  for (const double value : {0.1, 0.4, 0.2}) {
    mvc.add("right_soleus", value);
  }
  const auto result = mvc.finish("right_soleus");
  ASSERT_TRUE(result.ok) << result.summary;
  EXPECT_DOUBLE_EQ(result.data["maximum"].as<double>(), 0.4);
  EXPECT_EQ(result.summary, "400.000 mV");

  double sample = 0.2;
  EXPECT_FALSE(mvc.apply("right_soleus", sample)); /* not loaded yet */
  EXPECT_DOUBLE_EQ(sample, 0.2);
  ASSERT_TRUE(mvc.load("right_soleus", result.data));
  EXPECT_TRUE(mvc.apply("right_soleus", sample));
  EXPECT_DOUBLE_EQ(sample, 0.5);
}

TEST(EmgMvc, EveryMuscleHasItsOwn)
{
  EmgMvc mvc;
  YAML::Node data;
  data["maximum"] = 2.0;
  ASSERT_TRUE(mvc.load("right_soleus", data));
  double sample = 1.0;
  EXPECT_FALSE(mvc.apply("left_soleus", sample));
  EXPECT_TRUE(mvc.apply("right_soleus", sample));
  EXPECT_DOUBLE_EQ(sample, 0.5);
}

TEST(EmgMvc, AWeakSignalGivesNoResult)
{
  EmgMvc mvc;
  EXPECT_FALSE(mvc.finish("right_soleus").ok); /* never began */
  mvc.begin("right_soleus");
  mvc.add("right_soleus", 5.0e-6); /* below the smallest contraction, 10 uV */
  const auto result = mvc.finish("right_soleus");
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.summary.rfind("the signal is too weak", 0), 0U) << result.summary;
}

TEST(EmgMvc, ANewCollectionKeepsTheResultInUse)
{
  EmgMvc mvc;
  YAML::Node data;
  data["maximum"] = 2.0;
  ASSERT_TRUE(mvc.load("right_soleus", data));
  mvc.begin("right_soleus");
  mvc.add("right_soleus", 8.0);
  double sample = 1.0;
  EXPECT_TRUE(mvc.apply("right_soleus", sample));
  EXPECT_DOUBLE_EQ(sample, 0.5);
}

TEST(EmgMvc, AWrongResultIsRefused)
{
  EmgMvc mvc;
  YAML::Node zero;
  zero["maximum"] = 0.0;
  YAML::Node other;
  other["offset"] = 1.0;
  EXPECT_FALSE(mvc.load("right_soleus", zero));
  EXPECT_FALSE(mvc.load("right_soleus", other));
  EXPECT_FALSE(mvc.load("right_soleus", YAML::Node("text")));
  double sample = 1.0;
  EXPECT_FALSE(mvc.apply("right_soleus", sample));
}
