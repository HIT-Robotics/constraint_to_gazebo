# constraint_to_gazebo

## Overview

`constraint_to_gazebo` is a small utility package that converts `<constraint>` elements defined in a URDF/ARDF file into **Gazebo detachable joint plugins** to close kinematic loops in simulation. It is primarily used in launch files to verify ARDF-based closed-loop robots in Gazebo Sim.

It parses the URDF, generates the appropriate `<plugin>` XML elements (and `<preserveFixedJoint>` tags where needed), and inserts them back into the robot description. Additionally, `close_loop()` uses a numerical solver to shift joint origins and limits so that the zero position of the actuated joints (marked with `<transmission>`) forms a valid closed loop. Dummy links without an `<inertial>` element can be given minimal mass/inertia via `addMassesToDummyLinks()` to satisfy simulation requirements.

## Features

- Supports the most common constraint types (`link` / `fixed`, `revolute`, `prismatic`, `spherical`, `universal`).
- Generates a `gz::sim::systems::DetachableJoint` plugin for each constraint (and `<preserveFixedJoint>` for fixed helper joints).
- Simple Python API that adapts an `lxml.etree` robot description and returns the updated tree.
- Uses a numerical solver to compute a valid closed-loop configuration at the zero position of the actuated joints.
- Adds minimal `<inertial>` elements to links that lack one.

## Installation

The package depends on:

- `ament_cmake`
- `ament_cmake_python`
- `python3-lxml`
- `python3-numpy`
- `python3-scipy`
- `pinocchio` - self compiled with our urdfdom fork (for urdf parsing)
- `robot_model` - our solver for the constraint elements

## Usage (Python API)

```python
from lxml import etree
from constraint_to_gazebo.constraint_to_detachable_joint import addDetachableJoints
from constraint_to_gazebo.add_masses import addMassesToDummyLinks
from constraint_to_gazebo.close_loop import close_loop
from robot_model import RobotModel

# Provide the absolute path to your URDF file
urdf_path = "/path/to/robot.urdf"

# Parse the URDF and load the robot model
robot_model = RobotModel(urdf_path)
urdf_tree = etree.parse(urdf_path)

# Close the loops to a valid configuration at zero actuated joint positions
urdf_tree = close_loop(urdf_tree, robot_model)
# Add Gazebo detachable joint plugins and preserveFixedJoint tags
urdf_tree = addDetachableJoints(urdf_tree)
# Add minimal inertial elements to links without one
urdf_tree = addMassesToDummyLinks(urdf_tree)

# Serialize back to an XML string (or write to a file)
processed_urdf_xml = etree.tostring(urdf_tree, encoding='unicode')
with open('processed_robot.urdf', 'w') as f:
    f.write(processed_urdf_xml)
```

## Integration with ROS 2 launch

Use the provided functions in a `launch.py` to modify the robot description containing constraint elements. The resulting file can be loaded in gazebo.

## roadmap

- test with more robots
- improve documentation

## Contributing

Feel free to open issues or pull requests. When adding support for new constraint types, extend the `createDetachableJointElements` dispatch in `constraint_to_detachable_joint.py`.

## License

This package is released under the BSD license (see the `LICENSE` file in the repository).
