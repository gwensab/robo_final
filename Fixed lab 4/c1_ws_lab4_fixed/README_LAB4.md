# C1 Lab 4 delivery

The code implements the required single delivery. The manager sends Pick, waits
for a successful grasp/lift/stow sequence, sends NavigateToPose, then sends Place
and waits for release/lift/stow. Arm success requires joint feedback confirming
the final stow position. Camera detection and the second delivery are the
assignment's optional extra credit.

## 1. Install in a fresh workspace on the robot

Extract this ZIP under your robot's home folder. It creates
`~/c1_ws_lab4_fixed`. Use that folder to build. The archive contains the team's
source packages and excludes the nested course repo, C6 workspace, compiled
files, and logs that caused duplicate package discovery.

In a normal robot terminal, source Humble and the existing base workspace.
The robot's usual startup also sources its third-party camera and lidar packages.

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd ~/c1_ws_lab4_fixed
colcon list
colcon build --symlink-install --packages-up-to nav_manager
source install/setup.bash
ros2 interface show tutorial_interfaces/action/Pick
ros2 interface show tutorial_interfaces/action/Place
```

Each package name should appear once in `colcon list`. Build the workspace on
the robot so ROS generates interfaces for its installed Python and architecture.
For every additional terminal, source the robot's usual base setup and
`~/c1_ws_lab4_fixed/install/setup.bash`.

The four delivery packages are `nav_manager`, `rosbot_arm`, `tutorial_interfaces`,
and `rosbot_nav`. `rosbot` supplies your existing sensor launch. The older vision
packages are retained for your records and are outside this fixed-coordinate run.

## 2. Enter the delivery coordinates

Edit `src/nav_manager/config/delivery.yaml`. Uncomment `goal_position` and replace
the example with the final base pose that worked in RViz. This pose is where
the robot should park with the box within reach of the arm.

| Parameter | Meaning and units |
| --- | --- |
| `goal_position` | Map X, map Y in meters, then final heading in degrees |
| `block_position` | Pickup XYZ in meters in your existing Lab 3 IK base frame |
| `drop_position` | Release XYZ in meters in that same IK frame, measured at the destination |

The map target is deliberately unspecified because the archive contains no
measured delivery endpoint. The manager prints a configuration error if it is
missing. The pickup and release coordinates in the file are starting examples.
All three numbers in each array should be decimals, including zeros.

Edit `src/rosbot_arm/config/arm.yaml` to adjust arm calibration. The stow pose is
XYZ in meters followed by roll and pitch in degrees. The supplied
`[0.15, 0.0, 0.22, 0.0, -60.0]` passes your existing solver and pulse limits.
Both suggested stows in the assignment failed those limits in this snapshot.
Check physical clearance before the delivery. Gripper open/close pulses 600/300
come from your earlier pick launch. Confirm those values fit the actual block.

The existing IK equations, link lengths, servo IDs, and shoulder pulse limits
are preserved. Endpoint reachability checks cannot establish clearance along
the entire physical motion path. Watch the first stationary arm sequence.

## 3. Check the arm independently

Keep the base stationary. Start your arm nodes in one terminal.

```bash
ros2 launch rosbot_arm arm_launch.py
```

In another terminal, check state feedback and server discovery.

```bash
ros2 service call /get_angles tutorial_interfaces/srv/GetAngles '{}'
ros2 action info /pick
ros2 action info /place
```

`get_angles` should return positions for arm IDs 1 through 5. An absent driver,
empty response, or a service timeout must be corrected before the action can
verify stow. The code now awaits the driver's response asynchronously, avoiding
the original synchronous service deadlock.

Position the block at the measured pickup point and send Pick. The coordinates
below match the starting example in `delivery.yaml`; replace them with yours.

```bash
ros2 action send_goal --feedback /pick tutorial_interfaces/action/Pick \
  '{target: {x: 0.20, y: 0.0, z: 0.015}}'
```

Expect open, approach, target, grasp, lift, and stow feedback, followed by
`SUCCEEDED`. Confirm the block is actually held and the arm is tucked for driving.
The gripper command waits for its movement duration. Its exact closed pulse is
not required because a held block can stop the fingers before that pulse.
There is no grasp sensor in the supplied interfaces.

Test Place into a reachable box, replacing its coordinates as needed.

```bash
ros2 action send_goal --feedback /place tutorial_interfaces/action/Place \
  '{target: {x: 0.20, y: 0.0, z: 0.05}}'
```

Expect approach, target, release, lift, and stow, then `SUCCEEDED`. The arm checks
all planned endpoints before any commands. A joint timeout aborts the action,
sends a servo stop request, and prevents the manager from driving. Pick and Place
share one arm reservation, so concurrent requests are rejected.

To cancel an active pickup or placement, call the corresponding action's cancel
service. An empty request cancels that server's active goals. The arm server
then sends a servo stop request and returns CANCELED.

```bash
ros2 service call /pick/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
ros2 service call /place/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

For an individual manual pose command outside an action, `ros2 service call
/stop_arm std_srvs/srv/Trigger '{}'` sends a stop directly through the team
controller. During a delivery, Ctrl+C in the manager terminal cancels its active
action and stops the sequence.

Stop the arm-only launch before the next step, which starts the same nodes.

## 4. Bring up navigation and localize

```bash
ros2 launch nav_manager lab4_launch.py
```

This starts your sensor launch, arm controller, IK/actions, Nav2 with the provided
Robo_Lab map, and RViz. The base drivers are supplied by the robot's usual startup.
The delivery manager is initially disabled so you can localize and test goals.
If your sensors are already running, add `start_sensors:=false`.
For a remote/headless session, add `start_rviz:=false` and use your existing RViz.

In RViz, set the initial pose with 2D Pose Estimate, then send a nearby goal with
Nav2 Goal while the arm is stowed. Verify a straight drive, both turning
directions, a reverse segment when needed, and the final parking pose. The map
scan should stay aligned as the robot drives.

The edited YAML is `src/rosbot_nav/params/nav2_params.yaml`. It uses Humble plugin
names, Hybrid A* with Reeds-Shepp, Regulated Pure Pursuit with reversing, and an
Ackermann recovery tree in `src/nav_manager/config/ackermann_nav.xml`. Recovery
clears costmaps, waits, or reverses straight. It never requests an in-place spin.

The planner's 0.40 m radius starts from the supplied driver's 0.216 m wheelbase
and 30-degree steering limit, which imply about 0.374 m. Both costmaps use the
existing 0.22 m radius as their common starting footprint. Check both settings
against the physical robot and the passages on your chosen course.

Useful diagnostics when navigation cannot activate or move

```bash
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo map base_link
ros2 action info /navigate_to_pose
```

Look for active lifecycle states and a valid map-to-base transform. The launch
passes `use_sim_time:=false`. A missing scan/transform or uninitialized AMCL pose
requires sensor/localization correction before the delivery manager can succeed.

## 5. Run the full delivery

Return the robot to its measured starting square, restore the block, and update
its initial pose in RViz if it was moved. Keep the launch from step 4 running.
In a second sourced terminal, run

```bash
cd ~/c1_ws_lab4_fixed
ros2 run nav_manager nav_manager --ros-args \
  --params-file src/nav_manager/config/delivery.yaml
```

The expected manager states are INIT, PICK, NAVIGATE, PLACE, and DONE. Each goal
is sent once. Acceptance alone never advances the state. Arm success also checks
the action's `success` field. A failed action ends in FAILED with a nonzero exit
status. An action timeout or Ctrl+C requests cancellation and keeps spinning
briefly so the server can acknowledge it. If cancellation cannot be confirmed,
the manager explicitly logs that condition.

If using a single launch after localization has already been arranged, the
launch supports `start_manager:=true delivery_config:=/absolute/path/to/delivery.yaml`.

## 6. Complete the lab evidence on the bot

| Lab requirement | Implementation and evidence |
| --- | --- |
| Demonstrate Nav2 navigation | Step 4 and a recorded run on one assigned course |
| NavigateToPose action client | `nav_manager.py`, including acceptance, feedback, result, and cancellation |
| Pick and Place action servers | `ik_node.py`, both definitions under `tutorial_interfaces/action` |
| Delivery finite state machine | INIT to PICK to NAVIGATE to PLACE to DONE |
| Stow before driving | Pick waits for measured stow joint positions before succeeding |
| Parameter experiments | Record the physical effects in the table below |
| Obstacle response | Perform the instructed obstruction test and record what happens |
| Report and videos | Write your observations and include a playable demo video and AI appendix |

These are configuration changes and expected effects. Fill in actual effects
from your robot for the report.

| Parameter | Uploaded C1 value | Fixed starting value | Expected effect | Actual robot observation |
| --- | --- | --- | --- | --- |
| Planner plugin | `nav2_smac_planner::SmacPlannerHybrid` | `nav2_smac_planner/SmacPlannerHybrid` | Loads the Humble plugin | To record |
| RPP speed key | `max_linear_vel: 0.5` | `desired_linear_vel: 0.20` | Applies the Humble setting and reduces speed | To record |
| Rotate to heading | true | false | Follows moving turns and permits reversing | To record |
| Minimum turning radius | 0.20 m | 0.40 m | Plans wider feasible turns | To record |
| Global/local radius | 0.10/0.22 m | 0.22/0.22 m | Consistent collision geometry | To record |
| Inflation radius, both costmaps | 0.25 m | 0.40 m | Additional clearance around obstacles | To record |
| XY goal tolerance | 0.25 m | 0.06 m | Parks closer to the arm's required location | To record |
| Yaw goal tolerance | 0.25 rad | 0.15 rad | Better final approach alignment | To record |
| Progress check | 0.50 m in 10 s | 0.10 m in 15 s | Allows slow turns and approach motion | To record |
| AMCL motion model | Omni | Differential | Models planar forward/turning odometry | To record |

The 6 cm and 0.15 rad goal tolerances are starting values. Adjust them to actual
localization accuracy and the box opening. The release point is relative to the
robot, so parking error directly changes where the block lands.

## Scope and validation

See `CHANGED_FILES.md` for the exact edited paths. Maps, generic Nav2 launch
files, base drivers, URDFs, the course instructions, and `inverseKinematics.py`
are byte-for-byte preserved from their source snapshots. Duplicate reference
workspaces and build products were excluded from this new archive.

The offline tests execute the actual C1 node methods with an in-memory ROS
stand-in, the real IK equations, and simulated servos. They exercise delivery,
joint stalls, invalid targets, missing servers, service timeouts, cancellation,
and concurrent requests. Run them separately from ROS tests

```bash
python3 -m unittest discover -s tests -v
```

They require Python, numpy, and PyYAML. DDS, generated type support, colcon/CMake,
camera/lidar access, physical grasping, and the real Nav2 route still need the
robot tests above. This archive includes code and a run procedure, with places
for the measured observations required in your report.
