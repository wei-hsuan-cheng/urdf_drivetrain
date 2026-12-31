// Copyright (c) 2026, Wei-Hsuan Cheng.

#ifndef URDF_DRIVETRAIN__DRIVETRAIN_HPP_
#define URDF_DRIVETRAIN__DRIVETRAIN_HPP_

#include <map>
#include <string>
#include <vector>

namespace urdf_drivetrain
{

/**
 * Drivetrain of one joint, joint side (motor equivalent), SI, as identified by dynamics_identification
 * (drivetrain.yaml). From the custom child element of a URDF <joint>:
 *
 *   <drivetrain>
 *     <armature value="..."/>
 *     <friction coulomb="..." viscous="..." load_coulomb="..." stribeck="..." stribeck_velocity="..."
 *               coulomb_epsilon="..."/>
 *     <breakaway positive="..." negative="..."/>
 *   </drivetrain>
 *
 * Friction: tau_f = (coulomb + load_coulomb |g(q)|) tanh(v / coulomb_epsilon) + viscous v
 *                   + stribeck exp(-(v / stribeck_velocity)^2) tanh(v / coulomb_epsilon)
 * Every attribute is optional; a missing one takes the default below, the nominal drivetrain (no effect).
 */
struct JointDrivetrain
{
  double armature{0.0};            //!< reflected inertia [kg m^2] (armature_kg_m2)
  double coulomb{0.0};             //!< Coulomb friction [N m] (coulomb_nm)
  double viscous{0.0};             //!< viscous friction [N m / (rad/s)] (viscous_nm_s_per_rad)
  double load_coulomb{0.0};        //!< load-dependent Coulomb coefficient on |g(q)| [-]
  double stribeck{0.0};            //!< Stribeck amplitude [N m] (stribeck_delta_nm)
  double stribeck_velocity{0.2};   //!< Stribeck velocity [rad/s], > 0 (v_s_rad_s)
  double coulomb_epsilon{0.01};    //!< tanh width of the Coulomb sign [rad/s], > 0 (epsilon_rad_s)
  double breakaway_positive{0.0};  //!< static breakaway torque, + direction [N m] (static_breakaway.positive_nm)
  double breakaway_negative{0.0};  //!< static breakaway torque, - direction, a magnitude [N m]
};

/// Joint name -> drivetrain, for every <joint> of the URDF XML that has a <drivetrain> element.
/// Throws std::invalid_argument on malformed XML, an unknown element or attribute, or an invalid value
/// (not finite, negative, or stribeck_velocity / coulomb_epsilon not > 0).
std::map<std::string, JointDrivetrain> parse(const std::string & urdf_xml);

/// parse() of the URDF file at path. Throws std::invalid_argument if it cannot be read.
std::map<std::string, JointDrivetrain> parseFile(const std::string & path);

/// One number of JointDrivetrain.
enum class Field
{
  Armature,
  Coulomb,
  Viscous,
  LoadCoulomb,
  Stribeck,
  StribeckVelocity,
  CoulombEpsilon,
  BreakawayPositive,
  BreakawayNegative,
};

/// The value of field in d.
double get(const JointDrivetrain & d, Field field);

/// "<element> attribute" of field, e.g. "friction coulomb", for messages.
const char * name(Field field);

/// True for the fields that must be > 0 (stribeck_velocity, coulomb_epsilon); the others must be >= 0.
bool positive(Field field);

/// The value of field for each of joints, in that order:
///   overrides[i], if it is set (finite and >= 0, or > 0 for a positive() field),
///   else the <drivetrain> of joints[i] in drivetrain (from parse()),
///   else the nominal value (JointDrivetrain{}), the one with no effect.
/// overrides is empty (no override) or has one entry per joint; an unset entry (e.g. -1) takes the URDF value.
/// Throws std::invalid_argument on another size, or on a NaN / infinite entry.
std::vector<double> resolve(
  const std::map<std::string, JointDrivetrain> & drivetrain, const std::vector<std::string> & joints, Field field,
  const std::vector<double> & overrides = {});

/// resolve() with one override for every joint: value if it is set, else the URDF / nominal value of each joint.
std::vector<double> resolveAll(
  const std::map<std::string, JointDrivetrain> & drivetrain, const std::vector<std::string> & joints, Field field,
  double override_all);

/// The value shared by every entry of values (one per joint of joints), for a model that has one number for all
/// joints (e.g. a single coulomb_epsilon). Throws std::invalid_argument, naming the joints, if they differ.
double uniform(const std::vector<double> & values, const std::vector<std::string> & joints, Field field);

/// Joints of joints that have no <drivetrain> in drivetrain (they take the nominal values).
std::vector<std::string> missing(
  const std::map<std::string, JointDrivetrain> & drivetrain, const std::vector<std::string> & joints);

}  // namespace urdf_drivetrain

#endif  // URDF_DRIVETRAIN__DRIVETRAIN_HPP_
