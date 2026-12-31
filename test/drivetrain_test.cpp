// Copyright (c) 2026, Wei-Hsuan Cheng.

#include <gtest/gtest.h>

#include <stdexcept>
#include <cmath>
#include <string>
#include <vector>

#include "urdf_drivetrain/drivetrain.hpp"

namespace
{

std::string robot(const std::string & joint_body)
{
  return "<robot name='r'><link name='a'/><link name='b'/><link name='c'/>"
         "<joint name='j1' type='revolute'><parent link='a'/><child link='b'/>" + joint_body + "</joint>"
         "<joint name='j2' type='revolute'><parent link='b'/><child link='c'/></joint></robot>";
}

}  // namespace

TEST(UrdfDrivetrain, ReadsEveryField)
{
  const auto d = urdf_drivetrain::parse(robot(
    "<drivetrain><armature value='1.06'/>"
    "<friction coulomb='3.79' viscous='4.16' load_coulomb='0.01' stribeck='0.56' stribeck_velocity='0.02'"
    " coulomb_epsilon='0.02'/>"
    "<breakaway positive='3.56' negative='3.89'/></drivetrain>"));
  ASSERT_EQ(d.size(), 1u);  // j2 has no <drivetrain>
  const auto & j = d.at("j1");
  EXPECT_DOUBLE_EQ(j.armature, 1.06);
  EXPECT_DOUBLE_EQ(j.coulomb, 3.79);
  EXPECT_DOUBLE_EQ(j.viscous, 4.16);
  EXPECT_DOUBLE_EQ(j.load_coulomb, 0.01);
  EXPECT_DOUBLE_EQ(j.stribeck, 0.56);
  EXPECT_DOUBLE_EQ(j.stribeck_velocity, 0.02);
  EXPECT_DOUBLE_EQ(j.coulomb_epsilon, 0.02);
  EXPECT_DOUBLE_EQ(j.breakaway_positive, 3.56);
  EXPECT_DOUBLE_EQ(j.breakaway_negative, 3.89);
}

TEST(UrdfDrivetrain, MissingAttributesAreNominal)
{
  const auto j = urdf_drivetrain::parse(robot("<drivetrain/>")).at("j1");
  const urdf_drivetrain::JointDrivetrain nominal;
  EXPECT_EQ(j.armature, nominal.armature);
  EXPECT_EQ(j.coulomb, 0.0);
  EXPECT_EQ(j.stribeck_velocity, 0.2);
  EXPECT_EQ(j.coulomb_epsilon, 0.01);
  EXPECT_EQ(j.breakaway_negative, 0.0);
}

TEST(UrdfDrivetrain, RejectsTyposAndBadValues)
{
  EXPECT_THROW(urdf_drivetrain::parse(robot("<drivetrain armature='1'/>")), std::invalid_argument);
  EXPECT_THROW(urdf_drivetrain::parse(robot("<drivetrain><armature valu='1'/></drivetrain>")), std::invalid_argument);
  EXPECT_THROW(
    urdf_drivetrain::parse(robot("<drivetrain><armature value='1'/><armature value='2'/></drivetrain>")),
    std::invalid_argument);
  EXPECT_THROW(urdf_drivetrain::parse(robot("<drivetrain><frction coulomb='1'/></drivetrain>")), std::invalid_argument);
  EXPECT_THROW(urdf_drivetrain::parse(robot("<drivetrain><friction coulomb='-1'/></drivetrain>")), std::invalid_argument);
  EXPECT_THROW(urdf_drivetrain::parse(robot("<drivetrain><friction coulomb='x'/></drivetrain>")), std::invalid_argument);
  EXPECT_THROW(
    urdf_drivetrain::parse(robot("<drivetrain><friction stribeck_velocity='0'/></drivetrain>")), std::invalid_argument);
  EXPECT_THROW(urdf_drivetrain::parse(robot("<drivetrain/><drivetrain/>")), std::invalid_argument);
  EXPECT_THROW(urdf_drivetrain::parse("<robot"), std::invalid_argument);
}

TEST(UrdfDrivetrain, ResolveTakesOverrideThenUrdfThenNominal)
{
  using urdf_drivetrain::Field;
  const auto d = urdf_drivetrain::parse(robot(
    "<drivetrain><armature value='1.5'/><friction coulomb='2' coulomb_epsilon='0.05'/></drivetrain>"));
  const std::vector<std::string> joints{"j1", "j2", "unknown"};

  EXPECT_EQ(urdf_drivetrain::resolve(d, joints, Field::Armature), (std::vector<double>{1.5, 0.0, 0.0}));
  EXPECT_EQ(urdf_drivetrain::resolve(d, joints, Field::Armature, {-1.0, 0.3, -1.0}),
    (std::vector<double>{1.5, 0.3, 0.0}));
  EXPECT_EQ(urdf_drivetrain::resolve(d, joints, Field::Coulomb, {0.0, -1.0, -1.0}),
    (std::vector<double>{0.0, 0.0, 0.0}));  // 0 is a set value for a >= 0 field
  EXPECT_EQ(urdf_drivetrain::resolve(d, joints, Field::StribeckVelocity), (std::vector<double>{0.2, 0.2, 0.2}));
  EXPECT_EQ(urdf_drivetrain::resolveAll(d, joints, Field::CoulombEpsilon, -1.0),
    (std::vector<double>{0.05, 0.01, 0.01}));
  EXPECT_EQ(urdf_drivetrain::resolveAll(d, joints, Field::CoulombEpsilon, 0.0),
    (std::vector<double>{0.05, 0.01, 0.01}));  // 0 is unset for a > 0 field
  EXPECT_EQ(urdf_drivetrain::resolveAll(d, joints, Field::CoulombEpsilon, 0.02),
    (std::vector<double>{0.02, 0.02, 0.02}));
  EXPECT_THROW(urdf_drivetrain::resolve(d, joints, Field::Coulomb, {1.0}), std::invalid_argument);
  EXPECT_THROW(
    urdf_drivetrain::resolve(d, joints, Field::Coulomb, {1.0, std::nan(""), 1.0}), std::invalid_argument);
  EXPECT_EQ(urdf_drivetrain::missing(d, joints), (std::vector<std::string>{"j2", "unknown"}));
}

TEST(UrdfDrivetrain, UniformNeedsOneValue)
{
  using urdf_drivetrain::Field;
  const std::vector<std::string> joints{"j1", "j2"};
  EXPECT_EQ(urdf_drivetrain::uniform({0.05, 0.05}, joints, Field::CoulombEpsilon), 0.05);
  EXPECT_EQ(urdf_drivetrain::uniform({}, {}, Field::CoulombEpsilon), 0.01);
  EXPECT_THROW(urdf_drivetrain::uniform({0.05, 0.01}, joints, Field::CoulombEpsilon), std::invalid_argument);
}
