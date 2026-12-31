# Copyright (c) 2026, Wei-Hsuan Cheng.
"""The Python module against the same cases as drivetrain_test.cpp."""
import pytest

import urdf_drivetrain as ud


def robot(joint_body):
    return ("<robot name='r'><link name='a'/><link name='b'/><link name='c'/>"
            "<joint name='j1' type='revolute'><parent link='a'/><child link='b'/>" + joint_body + "</joint>"
            "<joint name='j2' type='revolute'><parent link='b'/><child link='c'/></joint></robot>")


def test_reads_every_field():
    d = ud.parse(robot("<drivetrain><armature value='1.06'/>"
                       "<friction coulomb='3.79' viscous='4.16' load_coulomb='0.01' stribeck='0.56' "
                       "stribeck_velocity='0.02' coulomb_epsilon='0.02'/>"
                       "<breakaway positive='3.56' negative='3.89'/></drivetrain>"))
    assert list(d) == ["j1"]
    assert d["j1"] == {"armature": 1.06, "coulomb": 3.79, "viscous": 4.16, "load_coulomb": 0.01, "stribeck": 0.56,
                       "stribeck_velocity": 0.02, "coulomb_epsilon": 0.02, "breakaway_positive": 3.56,
                       "breakaway_negative": 3.89}


def test_missing_attributes_are_nominal():
    assert ud.parse(robot("<drivetrain/>"))["j1"] == ud.NOMINAL


@pytest.mark.parametrize("body", [
    "<drivetrain armature='1'/>", "<drivetrain><armature valu='1'/></drivetrain>",
    "<drivetrain><armature value='1'/><armature value='2'/></drivetrain>",
    "<drivetrain><frction coulomb='1'/></drivetrain>", "<drivetrain><friction coulomb='-1'/></drivetrain>",
    "<drivetrain><friction coulomb='x'/></drivetrain>", "<drivetrain><friction stribeck_velocity='0'/></drivetrain>",
    "<drivetrain/><drivetrain/>"])
def test_rejects_typos_and_bad_values(body):
    with pytest.raises(ValueError):
        ud.parse(robot(body))


def test_resolve_takes_override_then_urdf_then_nominal():
    d = ud.parse(robot("<drivetrain><armature value='1.5'/><friction coulomb='2' coulomb_epsilon='0.05'/>"
                       "</drivetrain>"))
    joints = ["j1", "j2", "unknown"]
    assert ud.resolve(d, joints, "armature") == [1.5, 0.0, 0.0]
    assert ud.resolve(d, joints, "armature", [-1, 0.3, -1]) == [1.5, 0.3, 0.0]
    assert ud.resolve(d, joints, "coulomb", [0.0, -1, -1]) == [0.0, 0.0, 0.0]
    assert ud.resolve_all(d, joints, "coulomb_epsilon", 0.0) == [0.05, 0.01, 0.01]
    assert ud.resolve_all(d, joints, "coulomb_epsilon", 0.02) == [0.02] * 3
    with pytest.raises(ValueError):
        ud.resolve(d, joints, "coulomb", [1.0])
    assert ud.missing(d, joints) == ["j2", "unknown"]
    with pytest.raises(ValueError):
        ud.uniform([0.05, 0.01], ["j1", "j2"], "coulomb_epsilon")


def test_element_round_trips():
    values = {"armature": 0.004, "coulomb": 0.1, "viscous": 0.02, "coulomb_epsilon": 0.05}
    d = ud.parse(robot(ud.element(values)))["j1"]
    assert d == {**ud.NOMINAL, **values}
