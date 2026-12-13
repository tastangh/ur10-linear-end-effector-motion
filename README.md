# UR10 Linear End-Effector Motion (C++17 DH + DLS IK + ROS)

![C++17](https://img.shields.io/badge/Language-C%2B%2B17%20(-Wall%20-Werror)-00599C)
![Robotics](https://img.shields.io/badge/Manipulator-UR10%206--DOF%20IK-005A9C)
![CI](https://github.com/tastangh/ur10-linear-end-effector-motion/actions/workflows/ci.yml/badge.svg)
![License](https://img.shields.io/badge/License-Unlicensed-lightgrey)

Cartesian straight-line end-effector trajectory planner for the 6-DOF Universal Robots UR10 manipulator. Replaces the original stub IK with a standalone, zero-dependency C++17 kinematics engine (`include/ur10/kinematics.hpp`, `src/kinematics.cpp`) implementing exact Universal Robots UR10 standard Denavit-Hartenberg forward kinematics and Damped Least-Squares (Levenberg-Marquardt) numerical inverse kinematics, while preserving the ROS1 publisher node under `ros/ur10_linear_end_effector_motion/`.

## Visual Proof

### 3D Linear Cartesian Path & Joint-Space Trajectory (`41` Waypoints, `Max Err = 0.0010 mm`)
![UR10 Linear Trajectory](docs/assets/ur10-linear-trajectory.png)

## System Architecture

```mermaid
flowchart LR
    A["Cartesian Endpoints<br/>P0 -> P1 (meters)"] --> B["interpolate_linear<br/>N Uniform 3D Waypoints"]
    B --> C["UR10Kinematics::solve_position_ik_dls<br/>Numerical 3x6 Jacobian + DLS"]
    C --> D["UR10 Standard DH FK<br/>d1, a2, a3, d4, d5, d6"]
    D --> E["Joint Trajectory (q1..q6)<br/>Standalone CLI / ROS Node"]
```

## Repository Structure

```text
.
├── .github/workflows/ci.yml
├── docs/assets/
│   └── ur10-linear-trajectory.png
├── include/ur10/
│   └── kinematics.hpp
├── ros/ur10_linear_end_effector_motion/
│   ├── src/linear_motion_node.cpp
│   ├── CMakeLists.txt
│   └── package.xml
├── src/
│   ├── demo_main.cpp
│   └── kinematics.cpp
├── tests/
│   └── test_ur10_linear.cpp
├── Makefile
└── README.md
```

## Quick Start

```bash
# Build standalone C++17 UR10 kinematics + IK solver and run tests
make all
make test

# Run 41-waypoint linear trajectory benchmark
./build/ur10_linear_demo | head -n 6

# Clean build artifacts
make clean
```

## Verified Results & Benchmarks

Executed with compiled `./build/ur10_linear_demo` along `P0 = (0.55, -0.35, 0.45) m` to `P1 = (0.55, 0.40, 0.75) m` (`41` waypoints, damping `lambda = 0.05`, tolerance `1e-6 m`):

| Metric | Measured Result |
| :--- | :---: |
| Waypoints Converged | **`41 / 41`** (`100%`) |
| Mean Position Residual | **`0.00072 mm`** |
| Maximum Position Residual | **`0.00100 mm`** |

## Limitations

- **Position-Only DLS IK:** The standalone solver constrains 3D end-effector position `(x, y, z)` and does not enforce a fixed 6-DOF tool orientation `SO(3)` or joint-limit clamping (`[-2pi, 2pi]`).

## License

No `LICENSE` file is currently present in this repository. All rights remain with the author unless an open-source license is added.
