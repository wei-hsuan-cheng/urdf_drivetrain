# urdf_drivetrain

A `<drivetrain>` element for URDF joints, holding the reflected inertia (armature) and the joint friction of each actuated joint, with a C++ and a Python parser.
URDF has no field for either; urdfdom and Pinocchio ignore the element, so a URDF with it loads unchanged everywhere else.

## The element

```xml
<joint name="shoulder_pan_joint" type="revolute">
  ...
  <drivetrain>
    <armature value="0.04"/>
    <friction coulomb="0.055" viscous="0.18" load_coulomb="0" stribeck="0" stribeck_velocity="0.2" coulomb_epsilon="0.01"/>
    <breakaway positive="0.3" negative="0.3"/>
  </drivetrain>
</joint>
```

| Element | Attribute | Unit | Meaning | Nominal |
| --- | --- | --- | --- | --- |
| `armature` | `value` | kg m² | reflected rotor inertia, added to the mass-matrix diagonal | 0 |
| `friction` | `coulomb` | N m | Coulomb friction $f_c$ | 0 |
| | `viscous` | N m s/rad | viscous friction $f_v$ | 0 |
| | `load_coulomb` | – | Coulomb friction per N m of gravity torque, $k_c$ | 0 |
| | `stribeck` | N m | Stribeck amplitude $a_s$ | 0 |
| | `stribeck_velocity` | rad/s | Stribeck velocity $v_s$, > 0 | 0.2 |
| | `coulomb_epsilon` | rad/s | width $\varepsilon$ of the smooth Coulomb sign, > 0 | 0.01 |
| `breakaway` | `positive`, `negative` | N m | static breakaway torque in each direction (a magnitude) | 0 |

The friction law these describe is

$$
\tau_f(q, v) = \big(f_c + k_c\,|g(q)|\big)\tanh(v/\varepsilon) + f_v\,v + a_s\,e^{-(v/v_s)^2}\tanh(v/\varepsilon).
$$

Every element and attribute is optional. A missing one, or a joint without `<drivetrain>`, takes the nominal value, which has no effect.
The parsers reject unknown elements and attributes, values that are not finite, negative values, and a `stribeck_velocity` or `coulomb_epsilon` that is not > 0.

## Overrides

A consumer reads the URDF first and lets its own parameters override it. For one field (`Field::Coulomb`, ...) over a list of joints, `resolve` returns, for each joint:

1. the override entry, if it is set (finite and >= 0, or > 0 for `stribeck_velocity` and `coulomb_epsilon`),
2. else the joint's URDF value,
3. else the nominal value.

An empty override list keeps the URDF for every joint, and a negative entry (e.g. `-1`) keeps it for that joint. `resolveAll` takes one override for all joints. `uniform` returns the one value shared by all joints, for a model with a single parameter (e.g. one `coulomb_epsilon`), and throws if the joints differ. `missing` lists the joints without `<drivetrain>`.

## C++

```cpp
#include <urdf_drivetrain/drivetrain.hpp>

const auto drivetrain = urdf_drivetrain::parseFile(urdf_path);  // joint name -> JointDrivetrain
const std::vector<double> fc = urdf_drivetrain::resolve(drivetrain, joint_names, urdf_drivetrain::Field::Coulomb, fc_override);
const double eps = urdf_drivetrain::uniform(
  urdf_drivetrain::resolveAll(drivetrain, joint_names, urdf_drivetrain::Field::CoulombEpsilon, -1.0),
  joint_names, urdf_drivetrain::Field::CoulombEpsilon);
```

```cmake
find_package(urdf_drivetrain REQUIRED)
target_link_libraries(my_target PUBLIC urdf_drivetrain::urdf_drivetrain)
```

and `<depend>urdf_drivetrain</depend>` in `package.xml`. The library depends only on tinyxml2.

## Python

```python
import urdf_drivetrain

drivetrain = urdf_drivetrain.parse_file(urdf_path)  # {joint: {field: value}}
fc = urdf_drivetrain.resolve(drivetrain, joint_names, "coulomb", fc_override)
print(urdf_drivetrain.element({"armature": 0.004, "coulomb": 0.1}))  # the <drivetrain> XML, e.g. for a URDF generator
```

The fields are the attribute names above, with `breakaway_positive` and `breakaway_negative`. The module needs only the standard library.

## Build and test

```bash
cd ~/ros2_ws
git clone https://github.com/wei-hsuan-cheng/urdf_drivetrain.git src/urdf_drivetrain
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select urdf_drivetrain --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select urdf_drivetrain && colcon test-result --verbose
```

## License

BSD-3-Clause, see [LICENSE](LICENSE).
