# Local Pinocchio (C++ runtime subset)

Source: Pinocchio 3.4.0 C++ runtime from /opt/openrobots (Ubuntu 20.04, x86_64).

Contents:
- `include/pinocchio`: Pinocchio headers
- `lib/libpinocchio_default.so.3.4.0`
- `lib/libpinocchio_parsers.so.3.4.0`
- `lib/libcoal.so.3.0.1`

These are vendored so the workspace builds without installing Pinocchio.
They still require the normal Ubuntu/ROS system libraries (Eigen3, boost,
urdfdom, assimp, octomap, etc.).

Pinocchio is BSD-2-Clause; see upstream:
https://github.com/stack-of-tasks/pinocchio
