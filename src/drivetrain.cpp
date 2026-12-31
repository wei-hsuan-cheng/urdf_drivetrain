// Copyright (c) 2026, Wei-Hsuan Cheng.

#include "urdf_drivetrain/drivetrain.hpp"

#include <tinyxml2.h>

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace urdf_drivetrain
{
namespace
{

using Attribute = std::pair<const char *, double *>;

[[noreturn]] void fail(const std::string & joint, const std::string & what)
{
  throw std::invalid_argument("URDF joint '" + joint + "' <drivetrain>: " + what);
}

// Reads the attributes of element into the fields; any other attribute is an error (a typo would otherwise
// leave the nominal value in silently).
void readAttributes(const tinyxml2::XMLElement * element, const std::vector<Attribute> & fields, const std::string & joint)
{
  for (const tinyxml2::XMLAttribute * a = element->FirstAttribute(); a != nullptr; a = a->Next()) {
    double * target = nullptr;
    for (const auto & [name, field] : fields) {
      if (std::string(a->Name()) == name) {
        target = field;
      }
    }
    const std::string where = std::string("<") + element->Name() + "> attribute '" + a->Name() + "'";
    if (target == nullptr) {
      fail(joint, "unknown " + where);
    }
    double value = 0.0;
    if (a->QueryDoubleValue(&value) != tinyxml2::XML_SUCCESS) {
      fail(joint, where + " is not a number: '" + a->Value() + "'");
    }
    if (!std::isfinite(value) || value < 0.0) {
      fail(joint, where + " must be finite and >= 0, got " + a->Value());
    }
    *target = value;
  }
}

}  // namespace

std::map<std::string, JointDrivetrain> parse(const std::string & urdf_xml)
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf_xml.c_str(), urdf_xml.size()) != tinyxml2::XML_SUCCESS) {
    throw std::invalid_argument(std::string("URDF XML does not parse: ") + doc.ErrorStr());
  }
  const tinyxml2::XMLElement * robot = doc.FirstChildElement("robot");
  if (robot == nullptr) {
    throw std::invalid_argument("URDF XML has no <robot> element.");
  }

  std::map<std::string, JointDrivetrain> result;
  for (const auto * joint = robot->FirstChildElement("joint"); joint != nullptr;
    joint = joint->NextSiblingElement("joint"))
  {
    const auto * element = joint->FirstChildElement("drivetrain");
    if (element == nullptr) {
      continue;
    }
    const char * name_attr = joint->Attribute("name");
    const std::string name = name_attr ? name_attr : "";
    if (element->NextSiblingElement("drivetrain") != nullptr) {
      fail(name, "more than one <drivetrain> element");
    }

    JointDrivetrain d;
    readAttributes(element, {}, name);  // no attributes on <drivetrain> itself
    for (const auto * child = element->FirstChildElement(); child != nullptr; child = child->NextSiblingElement()) {
      const std::string tag = child->Name();
      if (child->NextSiblingElement(tag.c_str()) != nullptr) {
        fail(name, "more than one <" + tag + "> element");
      }
      if (tag == "armature") {
        readAttributes(child, {{"value", &d.armature}}, name);
      } else if (tag == "friction") {
        readAttributes(
          child,
          {{"coulomb", &d.coulomb}, {"viscous", &d.viscous}, {"load_coulomb", &d.load_coulomb},
           {"stribeck", &d.stribeck}, {"stribeck_velocity", &d.stribeck_velocity},
           {"coulomb_epsilon", &d.coulomb_epsilon}},
          name);
      } else if (tag == "breakaway") {
        readAttributes(child, {{"positive", &d.breakaway_positive}, {"negative", &d.breakaway_negative}}, name);
      } else {
        fail(name, "unknown element <" + tag + ">");
      }
    }
    if (!(d.stribeck_velocity > 0.0)) {
      fail(name, "<friction> stribeck_velocity must be > 0");
    }
    if (!(d.coulomb_epsilon > 0.0)) {
      fail(name, "<friction> coulomb_epsilon must be > 0");
    }
    result[name] = d;
  }
  return result;
}

std::map<std::string, JointDrivetrain> parseFile(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::invalid_argument("Cannot read URDF file '" + path + "'.");
  }
  std::stringstream buffer;
  buffer << file.rdbuf();
  return parse(buffer.str());
}

double get(const JointDrivetrain & d, Field field)
{
  switch (field) {
    case Field::Armature: return d.armature;
    case Field::Coulomb: return d.coulomb;
    case Field::Viscous: return d.viscous;
    case Field::LoadCoulomb: return d.load_coulomb;
    case Field::Stribeck: return d.stribeck;
    case Field::StribeckVelocity: return d.stribeck_velocity;
    case Field::CoulombEpsilon: return d.coulomb_epsilon;
    case Field::BreakawayPositive: return d.breakaway_positive;
    case Field::BreakawayNegative: return d.breakaway_negative;
  }
  throw std::invalid_argument("urdf_drivetrain: unknown field");
}

const char * name(Field field)
{
  switch (field) {
    case Field::Armature: return "armature value";
    case Field::Coulomb: return "friction coulomb";
    case Field::Viscous: return "friction viscous";
    case Field::LoadCoulomb: return "friction load_coulomb";
    case Field::Stribeck: return "friction stribeck";
    case Field::StribeckVelocity: return "friction stribeck_velocity";
    case Field::CoulombEpsilon: return "friction coulomb_epsilon";
    case Field::BreakawayPositive: return "breakaway positive";
    case Field::BreakawayNegative: return "breakaway negative";
  }
  return "unknown";
}

bool positive(Field field)
{
  return field == Field::StribeckVelocity || field == Field::CoulombEpsilon;
}

std::vector<double> resolve(
  const std::map<std::string, JointDrivetrain> & drivetrain, const std::vector<std::string> & joints, Field field,
  const std::vector<double> & overrides)
{
  if (!overrides.empty() && overrides.size() != joints.size()) {
    throw std::invalid_argument(
      std::string("Override of <drivetrain> ") + name(field) + ": " + std::to_string(overrides.size()) +
      " values for " + std::to_string(joints.size()) + " joints (empty = all from the URDF).");
  }
  std::vector<double> values;
  values.reserve(joints.size());
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (!overrides.empty()) {
      const double o = overrides[i];
      if (!std::isfinite(o)) {
        throw std::invalid_argument(
          std::string("Override of <drivetrain> ") + name(field) + " of joint '" + joints[i] + "' is not finite.");
      }
      if (positive(field) ? o > 0.0 : o >= 0.0) {
        values.push_back(o);
        continue;
      }
    }
    const auto it = drivetrain.find(joints[i]);
    values.push_back(get(it != drivetrain.end() ? it->second : JointDrivetrain{}, field));
  }
  return values;
}

std::vector<double> resolveAll(
  const std::map<std::string, JointDrivetrain> & drivetrain, const std::vector<std::string> & joints, Field field,
  double override_all)
{
  return resolve(drivetrain, joints, field, std::vector<double>(joints.size(), override_all));
}

double uniform(const std::vector<double> & values, const std::vector<std::string> & joints, Field field)
{
  if (values.empty()) {
    return get(JointDrivetrain{}, field);
  }
  for (std::size_t i = 1; i < values.size(); ++i) {
    if (values[i] != values[0]) {
      throw std::invalid_argument(
        std::string("<drivetrain> ") + name(field) + " must be the same on every joint of this model (one value): " +
        joints.at(0) + " has " + std::to_string(values[0]) + ", " + joints.at(i) + " has " +
        std::to_string(values[i]) + ". Set it once in the parameters to override all joints.");
    }
  }
  return values[0];
}

std::vector<std::string> missing(
  const std::map<std::string, JointDrivetrain> & drivetrain, const std::vector<std::string> & joints)
{
  std::vector<std::string> out;
  for (const auto & j : joints) {
    if (drivetrain.count(j) == 0) {
      out.push_back(j);
    }
  }
  return out;
}

}  // namespace urdf_drivetrain
