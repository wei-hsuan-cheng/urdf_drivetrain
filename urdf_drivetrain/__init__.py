# Copyright (c) 2026, Wei-Hsuan Cheng.
"""Python twin of urdf_drivetrain/drivetrain.hpp: the <drivetrain> element of URDF joints.

    <drivetrain>
      <armature value=".."/>
      <friction coulomb=".." viscous=".." load_coulomb=".." stribeck=".." stribeck_velocity=".." coulomb_epsilon=".."/>
      <breakaway positive=".." negative=".."/>
    </drivetrain>

Every attribute is optional; a missing one, or a joint without <drivetrain>, takes NOMINAL (no effect). The checks
are those of the C++ parser: an unknown element or attribute, a value that is not a finite number >= 0, or a
stribeck_velocity / coulomb_epsilon that is not > 0 raises ValueError.
"""
import math
import xml.etree.ElementTree as ET

# field -> (element, attribute)
FIELDS = {
    "armature": ("armature", "value"),
    "coulomb": ("friction", "coulomb"),
    "viscous": ("friction", "viscous"),
    "load_coulomb": ("friction", "load_coulomb"),
    "stribeck": ("friction", "stribeck"),
    "stribeck_velocity": ("friction", "stribeck_velocity"),
    "coulomb_epsilon": ("friction", "coulomb_epsilon"),
    "breakaway_positive": ("breakaway", "positive"),
    "breakaway_negative": ("breakaway", "negative"),
}
NOMINAL = {"armature": 0.0, "coulomb": 0.0, "viscous": 0.0, "load_coulomb": 0.0, "stribeck": 0.0,
           "stribeck_velocity": 0.2, "coulomb_epsilon": 0.01, "breakaway_positive": 0.0, "breakaway_negative": 0.0}
POSITIVE = ("stribeck_velocity", "coulomb_epsilon")


def _joint(element, joint):
    def fail(what):
        raise ValueError(f"URDF joint '{joint}' <drivetrain>: {what}")

    if element.attrib:
        fail(f"unknown <drivetrain> attribute '{next(iter(element.attrib))}'")
    d = dict(NOMINAL)
    seen = set()
    for child in element:
        if not isinstance(child.tag, str):
            continue  # a comment
        if child.tag in seen:
            fail(f"more than one <{child.tag}> element")
        seen.add(child.tag)
        names = {a: f for f, (e, a) in FIELDS.items() if e == child.tag}
        if not names:
            fail(f"unknown element <{child.tag}>")
        for attr, text in child.attrib.items():
            if attr not in names:
                fail(f"unknown <{child.tag}> attribute '{attr}'")
            try:
                value = float(text)
            except ValueError:
                fail(f"<{child.tag}> attribute '{attr}' is not a number: '{text}'")
            if not math.isfinite(value) or value < 0.0:
                fail(f"<{child.tag}> attribute '{attr}' must be finite and >= 0, got {text}")
            d[names[attr]] = value
    for f in POSITIVE:
        if not d[f] > 0.0:
            fail(f"<friction> {FIELDS[f][1]} must be > 0")
    return d


def parse(urdf_xml):
    """Joint name -> {field: value} (FIELDS), for every joint of the URDF XML string that has a <drivetrain>."""
    return _parse_root(ET.fromstring(urdf_xml))


def parse_file(path):
    """parse() of the URDF file at path."""
    return _parse_root(ET.parse(path).getroot())


def _parse_root(robot):
    if robot.tag != "robot":
        raise ValueError("URDF XML has no <robot> element.")
    out = {}
    for joint in robot.findall("joint"):
        elements = joint.findall("drivetrain")
        if not elements:
            continue
        name = joint.get("name", "")
        if len(elements) > 1:
            raise ValueError(f"URDF joint '{name}' <drivetrain>: more than one <drivetrain> element")
        out[name] = _joint(elements[0], name)
    return out


def is_set(field, value):
    """True if an override value is set: finite and >= 0, or > 0 for stribeck_velocity and coulomb_epsilon."""
    v = float(value)
    return math.isfinite(v) and (v > 0.0 if field in POSITIVE else v >= 0.0)


def resolve(drivetrain, joints, field, overrides=()):
    """The value of field for each of joints: overrides[i] if set (is_set), else the joint's <drivetrain> in
    drivetrain (from parse), else NOMINAL. overrides is empty or has one entry per joint (e.g. -1 = unset)."""
    overrides = list(overrides or [])
    if overrides and len(overrides) != len(joints):
        raise ValueError(f"Override of <drivetrain> {field}: {len(overrides)} values for {len(joints)} joints "
                         "(empty = all from the URDF).")
    out = []
    for i, joint in enumerate(joints):
        if overrides:
            if not math.isfinite(float(overrides[i])):
                raise ValueError(f"Override of <drivetrain> {field} of joint '{joint}' is not finite.")
            if is_set(field, overrides[i]):
                out.append(float(overrides[i]))
                continue
        out.append(drivetrain.get(joint, NOMINAL)[field])
    return out


def resolve_all(drivetrain, joints, field, override_all):
    """resolve() with one override for every joint."""
    return resolve(drivetrain, joints, field, [override_all] * len(joints))


def uniform(values, joints, field):
    """The value shared by every entry of values (one per joint), for a model with one number for all joints."""
    if not values:
        return NOMINAL[field]
    for joint, v in zip(joints, values):
        if v != values[0]:
            raise ValueError(f"<drivetrain> {field} must be the same on every joint of this model (one value): "
                             f"{joints[0]} has {values[0]}, {joint} has {v}. Set it once in the parameters to "
                             "override all joints.")
    return values[0]


def missing(drivetrain, joints):
    """Joints without <drivetrain> (they take NOMINAL)."""
    return [j for j in joints if j not in drivetrain]


def element(values, indent="    "):
    """The <drivetrain> XML of one joint from {field: value} (a field left out is not written: nominal)."""
    def fmt(v):
        return repr(float(v))

    lines = [indent + "<drivetrain>"]
    for tag in ("armature", "friction", "breakaway"):
        attrs = [f'{a}="{fmt(values[f])}"' for f, (e, a) in FIELDS.items() if e == tag and f in values]
        if attrs:
            lines.append(f"{indent}  <{tag} " + " ".join(attrs) + "/>")
    lines.append(indent + "</drivetrain>")
    return "\n".join(lines)
