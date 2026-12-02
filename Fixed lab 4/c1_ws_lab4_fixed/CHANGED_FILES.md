# File changes for C1 Lab 4

The source patch affects the team's manager, arm controller/actions, interface
package, navigation parameter file, and a small sensor-launch option. The
supplied base robot stack is provided through the robot's existing underlay.

| Change | Path | Purpose |
| --- | --- | --- |
| Added | `README_LAB4.md` | Robot build, setup, calibration, run sequence, requirements mapping, and observation table. |
| Added | `src/nav_manager/config/ackermann_nav.xml` | Humble navigation recovery using clear, wait, and straight reverse. |
| Added | `src/nav_manager/config/delivery.yaml` | Expose measured delivery coordinates and timeouts. |
| Added | `src/nav_manager/launch/lab4_launch.py` | Start the existing sensors, arm actions, Nav2 and optional manager/RViz. |
| Modified | `src/nav_manager/nav_manager/nav_manager.py` | Complete action lifecycle, deadlines, cancellation, failure state, finite coordinates, and degree-based heading. |
| Modified | `src/nav_manager/package.xml` | Declare actual ROS runtime and launch dependencies. |
| Modified | `src/nav_manager/setup.py` | Install the team launch and configuration files. |
| Modified | `src/rosbot/launch/sensors_launch.py` | Add a start_sensor_rviz option, defaulting to the previous behavior, to avoid two RViz processes in the combined launch. |
| Added | `src/rosbot_arm/config/arm.yaml` | Expose stow, approach, gripper, timing and measured-joint tolerances. |
| Modified | `src/rosbot_arm/launch/arm_launch.py` | Load arm parameters and start the team controller and action servers. |
| Modified | `src/rosbot_arm/launch/pick_launch.py` | Keep the old launch name as an entry point for the current arm servers, replacing references to absent modules. |
| Modified | `src/rosbot_arm/package.xml` | Use the actual tutorial_interfaces package and declare its dependencies. |
| Modified | `src/rosbot_arm/rosbot_arm/arm_control.py` | Await joint-state replies without blocking ROS callbacks, bound reads, preserve servo limits, and send stop requests. |
| Modified | `src/rosbot_arm/rosbot_arm/ik_node.py` | Add Pick/Place servers, endpoint checks, stage feedback, cancellation, and measured joint completion using the existing solver. |
| Modified | `src/rosbot_arm/setup.py` | Install arm parameters and remove registrations for modules absent from the source snapshot. |
| Modified | `src/rosbot_nav/params/nav2_params.yaml` | Apply Humble plugin names and car-compatible control/recovery plus consistent geometry and conservative starter tuning. |
| Modified | `src/tutorial_interfaces/CMakeLists.txt` | Generate Pick/Place and declare message dependencies. |
| Added | `src/tutorial_interfaces/action/Pick.action` | Define pickup goal, result, and stage feedback. |
| Added | `src/tutorial_interfaces/action/Place.action` | Define release goal, result, and stage feedback. |
| Modified | `src/tutorial_interfaces/package.xml` | Declare interface generators, action/message dependencies, and runtime. |
| Added | `tests/fake_ros.py` | Virtual ROS transport and clock for repeatable offline checks. |
| Added | `tests/test_delivery_offline.py` | 23 tests exercising actual team code, failure cases, and source packaging. |

This file is also new. The original C1 snapshot has 98 source files in the seven
top-level team packages. Byte comparisons verify that every other original
source file is identical, including inverseKinematics.py, the maps, generic
Nav2 launch files, URDFs, vision files, and lidar filtering configuration.
The separately attached starter repository and instruction PDF are reference
inputs.

The replacement ZIP contains a fresh c1_ws_lab4_fixed folder. It excludes the
nested megn441-lab4 and c6_ws copies, all build/install/log trees, Python caches,
and Git metadata.

Defaults selected for implementation include the solver-valid stow pose,
2-second arm moves, 600/300 gripper pulses from the earlier launch,
0.20 m/s drive speed, 0.40 m turning radius, and 0.22 m costmap radius.
These numerical choices require stationary arm and route checks on the bot.
No measured map delivery endpoint is present in the uploaded source, so set
goal_position in delivery.yaml before starting the manager.

Validation performed here includes Python compilation, XML/YAML parsing,
interface/client field consistency, installed executable module resolution,
protected-file byte comparisons, unique package names, and 23 offline tests.
The offline suite uses the actual node code and solver with simulated ROS
transport and servos. ROS/DDS, colcon generation, and physical operation require
the commands and checks in README_LAB4.md on the robot.
