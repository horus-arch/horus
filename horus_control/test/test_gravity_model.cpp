/**
 * @file test_gravity_model.cpp
 * @brief The torques of GravityModel against those computed by hand for a leg of two links and a leg of one.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "horus_control/gravity_compensation/gravity_model.hpp"

namespace
{

constexpr double kG = 9.81; /**< gravity [m/s^2] */

/**
 * @brief A link with its mass below its joint.
 * @param name  Of the link.
 * @param mass  [kg]; 0: none.
 * @param down  How far below the joint its centre of mass is [m].
 * @return Its URDF.
 */
std::string link(const std::string & name, double mass, double down)
{
  if (mass == 0.0) {
    return "<link name='" + name + "'/>";
  }
  return "<link name='" + name + "'><inertial><origin xyz='0 0 " + std::to_string(-down) +
         "'/><mass value='" + std::to_string(mass) +
         "'/><inertia ixx='0.01' iyy='0.01' izz='0.01' ixy='0' ixz='0' iyz='0'/></inertial>" +
         "</link>";
}

/**
 * @brief A joint that turns about y.
 * @param name    Of the joint.
 * @param parent  Link above.
 * @param child   Link below.
 * @param down    How far below the parent's frame it is [m].
 * @param axis    "0 -1 0" or "0 1 0".
 * @return Its URDF.
 */
std::string joint(
  const std::string & name, const std::string & parent, const std::string & child, double down,
  const std::string & axis)
{
  return "<joint name='" + name + "' type='revolute'><parent link='" + parent + "'/><child link='" +
         child + "'/><origin xyz='0 0 " + std::to_string(-down) + "'/><axis xyz='" + axis +
         "'/><limit lower='-3' upper='3' effort='100' velocity='3'/></joint>";
}

/** @brief A pelvis with a right leg of two links, a left leg of one, and a link without mass. */
const std::string kUrdf = "<robot name='legs'>" + link("pelvis", 0.0, 0.0) +
                          link("right_thigh", 2.0, 0.5) + link("right_shank", 1.0, 0.5) +
                          link("left_thigh", 3.0, 0.4) + link("strap", 0.0, 0.0) +
                          joint("right_hip_sagittal", "pelvis", "right_thigh", 0.0, "0 -1 0") +
                          joint("right_knee_sagittal", "right_thigh", "right_shank", 1.0, "0 1 0") +
                          joint("left_hip_sagittal", "pelvis", "left_thigh", 0.0, "0 -1 0") +
                          "<joint name='strap' type='fixed'><parent link='left_thigh'/><child "
                          "link='strap'/></joint></robot>";

/**
 * @brief Positions in the order of the model.
 * @param model  Loaded.
 * @param named  Position of each joint, by name [rad].
 * @return Them in its order.
 */
std::vector<double> ordered(
  const horus_control::GravityModel & model, const std::map<std::string, double> & named)
{
  std::vector<double> q;
  for (const auto & name : model.positions()) {
    q.push_back(named.at(name));
  }
  return q;
}

}  // namespace

TEST(GravityModel, GivesTheTorqueThatHoldsEachJoint)
{
  horus_control::GravityModel model;
  std::string why;
  /* any order, and not every joint: the left hip is read but not asked for */
  ASSERT_TRUE(
    model.load(kUrdf, {"right_knee_sagittal", "right_hip_sagittal"}, {0.0, 0.0, -kG}, why))
    << why;
  EXPECT_EQ(model.positions().size(), 3U);

  const double hip = 0.5;  /* forward [rad] */
  const double knee = 0.3; /* the shank goes back [rad] */
  std::vector<double> tau(2, 0.0);
  ASSERT_TRUE(model.compute(
    ordered(
      model,
      {{"right_hip_sagittal", hip}, {"right_knee_sagittal", knee}, {"left_hip_sagittal", 0.8}}),
    tau));
  /* The thigh hangs from the hip, the shank from the knee 1 m below; the shank leans forward by hip - knee. */
  const double shank = 1.0 * kG * 0.5 * std::sin(hip - knee);
  EXPECT_NEAR(tau[0], -shank, 1e-9);
  EXPECT_NEAR(
    tau[1], 2.0 * kG * 0.5 * std::sin(hip) + 1.0 * kG * 1.0 * std::sin(hip) + shank, 1e-9);
}

TEST(GravityModel, ALegDoesNotCarryTheOther)
{
  horus_control::GravityModel model;
  std::string why;
  ASSERT_TRUE(model.load(kUrdf, {"left_hip_sagittal"}, {0.0, 0.0, -kG}, why)) << why;
  std::vector<double> tau(1, 0.0);
  ASSERT_TRUE(model.compute(
    ordered(
      model,
      {{"right_hip_sagittal", 1.0}, {"right_knee_sagittal", 1.0}, {"left_hip_sagittal", -0.4}}),
    tau));
  EXPECT_NEAR(tau[0], 3.0 * kG * 0.4 * std::sin(-0.4), 1e-9);
}

TEST(GravityModel, TakesGravityInTheFrameOfTheRoot)
{
  horus_control::GravityModel model;
  std::string why;
  /* the pelvis lies on its back: gravity points along its x, and a straight leg is held horizontal */
  ASSERT_TRUE(model.load(kUrdf, {"left_hip_sagittal"}, {kG, 0.0, 0.0}, why)) << why;
  std::vector<double> tau(1, 0.0);
  ASSERT_TRUE(model.compute(std::vector<double>(3, 0.0), tau));
  EXPECT_NEAR(std::abs(tau[0]), 3.0 * kG * 0.4, 1e-9);
}

TEST(GravityModel, RefusesWhatItCannotUse)
{
  horus_control::GravityModel model;
  std::string why;
  EXPECT_FALSE(model.load("<robot", {"left_hip_sagittal"}, {0.0, 0.0, -kG}, why));
  EXPECT_EQ(why, "the description of the device cannot be read");
  EXPECT_FALSE(model.load(kUrdf, {"strap"}, {0.0, 0.0, -kG}, why));
  EXPECT_EQ(why, "the joint strap does not move in the description of the device");
  EXPECT_FALSE(model.load(kUrdf, {"left_knee_sagittal"}, {0.0, 0.0, -kG}, why));
  std::vector<double> tau(1, 0.0);
  EXPECT_FALSE(model.compute(std::vector<double>(3, 0.0), tau)); /* not loaded */

  ASSERT_TRUE(model.load(kUrdf, {"left_hip_sagittal"}, {0.0, 0.0, -kG}, why));
  EXPECT_FALSE(model.compute(std::vector<double>(2, 0.0), tau));
  std::vector<double> two(2, 0.0);
  EXPECT_FALSE(model.compute(std::vector<double>(3, 0.0), two));
}
