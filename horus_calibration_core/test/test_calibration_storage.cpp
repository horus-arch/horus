/**
 * @file test_calibration_storage.cpp
 * @brief The calibration files: what is saved is found and read again, per subject, and the newest one wins.
 */

#include <gtest/gtest.h>
#include <sys/resource.h>

#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "horus_calibration_core/calibration_storage.hpp"

using horus_calibration_core::CalibrationStorage;

/** @brief A data folder that is removed after the test. */
class CalibrationStorageTest : public ::testing::Test
{
protected:
  /** @brief Make an empty data folder. */
  void SetUp() override
  {
    root_ = std::filesystem::temp_directory_path() /
            ("horus_store_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) +
             ::testing::UnitTest::GetInstance()->current_test_info()->name());
    std::filesystem::remove_all(root_);
  }

  /** @brief Remove the data folder. */
  void TearDown() override { std::filesystem::remove_all(root_); }

  /**
   * @brief A result with one number.
   * @param value  The number.
   * @return The result.
   */
  static YAML::Node result(double value)
  {
    YAML::Node node;
    node["maximum"] = value;
    return node;
  }

  std::filesystem::path root_; /**< the data folder */
};

TEST_F(CalibrationStorageTest, WhatIsSavedIsReadAgain)
{
  const CalibrationStorage store(root_.string());
  const auto file = store.save("S01", "/human/emg", "mvc", "right_soleus", "pkg/Mvc", result(0.5));
  EXPECT_EQ(file.rfind("subjects/S01/calibrations/human/emg/mvc/right_soleus/", 0), 0U) << file;
  EXPECT_TRUE(std::filesystem::is_regular_file(root_ / file));

  const auto content = store.read(file);
  EXPECT_EQ(content["node"].as<std::string>(), "/human/emg");
  EXPECT_EQ(content["calibration"].as<std::string>(), "mvc");
  EXPECT_EQ(content["unit"].as<std::string>(), "right_soleus");
  EXPECT_EQ(content["plugin"].as<std::string>(), "pkg/Mvc");
  EXPECT_FALSE(content["time"].as<std::string>().empty());
  EXPECT_DOUBLE_EQ(content["result"]["maximum"].as<double>(), 0.5);
}

TEST_F(CalibrationStorageTest, TheNewestFileWinsAndTheOlderStays)
{
  const CalibrationStorage store(root_.string());
  const auto first = store.save("S01", "/human/emg", "mvc", "right_soleus", "pkg/Mvc", result(1.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  const auto second =
    store.save("S01", "/human/emg", "mvc", "right_soleus", "pkg/Mvc", result(2.0));
  EXPECT_NE(first, second);
  EXPECT_EQ(store.used("S01", "/human/emg", "mvc", "right_soleus"), second);
  EXPECT_DOUBLE_EQ(store.read(first)["result"]["maximum"].as<double>(), 1.0);
}

TEST_F(CalibrationStorageTest, AnOlderFileCanBeChosenUntilTheNextSave)
{
  const CalibrationStorage store(root_.string());
  const auto save = [&store](double maximum) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    return store.save("S01", "/human/emg", "mvc", "right_soleus", "pkg/Mvc", result(maximum));
  };
  EXPECT_TRUE(store.files("S01", "/human/emg", "mvc", "right_soleus").empty());
  EXPECT_FALSE(store.used("S01", "/human/emg", "mvc", "right_soleus"));
  const auto first = save(1.0);
  const auto second = save(2.0);
  EXPECT_EQ(
    store.files("S01", "/human/emg", "mvc", "right_soleus"),
    (std::vector<std::string>{second, first}));
  EXPECT_EQ(store.used("S01", "/human/emg", "mvc", "right_soleus"), second);

  store.choose(first);
  EXPECT_EQ(store.used("S01", "/human/emg", "mvc", "right_soleus"), first);
  EXPECT_EQ(
    store.files("S01", "/human/emg", "mvc", "right_soleus").size(),
    2U); /* the choice is no result */

  const auto third = save(3.0); /* a new calibration is used, whatever was chosen before */
  EXPECT_EQ(store.used("S01", "/human/emg", "mvc", "right_soleus"), third);
}

TEST_F(CalibrationStorageTest, EverySubjectUnitAndCalibrationHasItsOwnFiles)
{
  const CalibrationStorage store(root_.string());
  const auto file = store.save("S01", "/human/emg", "mvc", "right_soleus", "pkg/Mvc", result(1.0));
  EXPECT_EQ(store.used("S01", "/human/emg", "mvc", "right_soleus"), file);
  EXPECT_FALSE(store.used("S02", "/human/emg", "mvc", "right_soleus"));
  EXPECT_FALSE(store.used("S01", "/human/emg", "mvc", "left_soleus"));
  EXPECT_FALSE(store.used("S01", "/human/emg", "rest", "right_soleus"));
  EXPECT_FALSE(store.used("S01", "/human/other", "mvc", "right_soleus"));
}

TEST_F(CalibrationStorageTest, TheLimitsOfASubjectAreFoundAlsoThoseThatNobodyAsksFor)
{
  const CalibrationStorage store(root_.string());
  EXPECT_TRUE(store.limits("S01", "/devices/arm/calibration").empty());
  const auto save = [&store](const std::string & node, const std::string & name, bool limits) {
    return store.save("S01", node, name, "elbow", "pkg/Range", result(0.5), "", limits);
  };
  save("/devices/arm/calibration", "zero", false);
  save("/devices/arm/calibration", "range", true);
  save("/devices/leg/calibration", "swing", true);
  EXPECT_EQ(store.limits("S01", "/devices/arm/calibration"), std::vector<std::string>{"range"});
  EXPECT_TRUE(store.limits("S02", "/devices/arm/calibration").empty());
}

TEST_F(CalibrationStorageTest, ANameThatCannotBeAFolderIsRefused)
{
  const CalibrationStorage store(root_.string());
  EXPECT_THROW(
    store.save("../S01", "/human/emg", "mvc", "right_soleus", "p", result(1.0)),
    std::runtime_error);
  EXPECT_THROW(
    store.save("S01", "/human/emg", "mvc", "right soleus", "p", result(1.0)), std::runtime_error);
  EXPECT_THROW(store.save("S01", "/", "mvc", "right_soleus", "p", result(1.0)), std::runtime_error);
  EXPECT_THROW(
    store.save("", "/human/emg", "mvc", "right_soleus", "p", result(1.0)), std::runtime_error);
  EXPECT_FALSE(store.used("../S01", "/human/emg", "mvc", "right_soleus"));
  EXPECT_FALSE(std::filesystem::exists(root_ / "subjects"));
}

TEST_F(CalibrationStorageTest, AFileThatIsNotACalibrationIsRefused)
{
  const CalibrationStorage store(root_.string());
  std::filesystem::create_directories(root_ / "subjects");
  std::ofstream(root_ / "subjects/half.yaml") << "node: /human/emg\n";
  EXPECT_THROW(store.read("subjects/half.yaml"), std::runtime_error);
  EXPECT_THROW(store.read("subjects/none.yaml"), std::runtime_error);
}

TEST_F(CalibrationStorageTest, AFileThatIsStillWrittenIsNotFound)
{
  const CalibrationStorage store(root_.string());
  const auto file = store.save("S01", "/human/emg", "mvc", "right_soleus", "pkg/Mvc", result(1.0));
  const auto folder = (root_ / file).parent_path();
  std::ofstream(folder / "9999-01-01_00-00-00-000.yaml.new") << "half";
  EXPECT_EQ(store.used("S01", "/human/emg", "mvc", "right_soleus"), file);
}

TEST_F(CalibrationStorageTest, AFileThatCannotBeWrittenIsNotSavedAndTheOneBeforeStays)
{
  const CalibrationStorage store(root_.string());
  const auto first = store.save("S01", "/human/emg", "mvc", "right_soleus", "pkg/Mvc", result(1.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  const auto second =
    store.save("S01", "/human/emg", "mvc", "right_soleus", "pkg/Mvc", result(2.0));

  /* As a full disk: a file can be made, and nothing can be written into it. */
  const auto before = std::signal(SIGXFSZ, SIG_IGN);
  rlimit limit{};
  getrlimit(RLIMIT_FSIZE, &limit);
  const rlimit full{0, limit.rlim_max};
  setrlimit(RLIMIT_FSIZE, &full);
  bool saved = true;
  bool chosen = true;
  try {
    static_cast<void>(
      store.save("S01", "/human/emg", "mvc", "right_soleus", "pkg/Mvc", result(3.0)));
  } catch (const std::runtime_error &) {
    saved = false;
  }
  try {
    store.choose(first);
  } catch (const std::runtime_error &) {
    chosen = false;
  }
  setrlimit(RLIMIT_FSIZE, &limit); /* before anything is printed */
  std::signal(SIGXFSZ, before);

  EXPECT_FALSE(saved);
  EXPECT_FALSE(chosen);
  EXPECT_EQ(store.files("S01", "/human/emg", "mvc", "right_soleus").size(), 2U);
  EXPECT_EQ(store.used("S01", "/human/emg", "mvc", "right_soleus"), second);
  std::size_t left = 0;
  for (const auto & entry : std::filesystem::recursive_directory_iterator(root_)) {
    left += entry.is_regular_file() ? 1 : 0;
  }
  EXPECT_EQ(left, 2U); /* nothing half-written stays */
}
