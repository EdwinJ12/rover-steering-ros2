# rover_steering

Four-mode steering controller for a six-wheel, all-wheel-independent-steering rover, as a ROS 2 (Python, `ament_python`) package.

It takes a standard `geometry_msgs/Twist` plus a steering-mode command and outputs a **steering angle and rolling speed for each of the six wheels**. The kinematics core is plain Python with no ROS dependency and is unit tested.

![steering modes](docs/steering_modes.svg)

## Modes

| Mode | Command used | Where the instantaneous centre of rotation (ICR) sits | Behaviour |
|---|---|---|---|
| `ackermann` | `linear.x`, `angular.z` | rear axle line | rear wheels straight, front wheels steer, inner wheel steers more than outer |
| `four_wheel` | `linear.x`, `angular.z` | middle axle line | front and rear counter-steer, tighter turning circle |
| `crab` | `linear.x`, `linear.y` | at infinity | all wheels parallel, rover translates at an angle |
| `pivot` | `angular.z` | body centre | spin on the spot, wheels tangent to a circle |

## How it works

A rigid body with twist `(Vx, Vy, W)` at its origin moves a wheel at `(x, y)` with velocity

```
vx_i = Vx - W*y        vy_i = Vy + W*x
```

Each wheel is steered along that vector and rolled at its magnitude, so no wheel scrubs sideways. The modes differ only in how the operator command becomes `(Vx, Vy, W)`, i.e. where the ICR is placed (`rover_steering/kinematics.py`).

Handling worth knowing about:

- **Steering limit:** angles are folded into [-90°, 90°]. A wheel that would need to point backwards steers the short way round and rolls in reverse.
- **Speed saturation:** if any wheel exceeds `max_wheel_speed`, *all* speeds are scaled by the same factor so the turn shape is preserved.
- **Command watchdog:** wheel speeds go to zero if `cmd_vel` is silent for `cmd_timeout` seconds.
- **Safe mode switching:** changing mode zeroes the command until a fresh `cmd_vel` arrives, so the rover never re-steers six wheels while moving.

## Interfaces

| Topic | Type | Direction |
|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | in |
| `steering_mode` | `std_msgs/String` (`ackermann`, `four_wheel`, `crab`, `pivot`) | in |
| `wheel_steer_angles` | `std_msgs/Float64MultiArray` (rad) | out |
| `wheel_speeds` | `std_msgs/Float64MultiArray` (m/s) | out |

Array order: `FL, ML, RL, FR, MR, RR`. Parameters are in `config/rover.yaml`.

> The geometry in `config/rover.yaml` is **placeholder**. Replace `axle_spacing` and `half_track` with your rover's measured dimensions.

## Build and run

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/EdwinJ12/rover-steering-ros2.git rover_steering
cd ~/ros2_ws && colcon build --packages-select rover_steering
source install/setup.bash

ros2 launch rover_steering rover_steering.launch.py

# other terminals
ros2 topic pub /steering_mode std_msgs/msg/String "{data: four_wheel}" --once
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.6}}" -r 10
ros2 topic echo /wheel_steer_angles
```

## Simulation

`rover_steering/sim.py` closes the loop with a simulated rover body (pure Python, tested). It models steering joints with a finite slew rate, recovers the body motion the wheels actually produce, and integrates the pose.

![simulation](docs/simulation.svg)

The scripted drive above goes through all four modes. The right plot is the interesting part: if the rover drives while its wheels are still turning to a new angle, the wheels fight each other (peak scrub about 0.29 m/s). Holding drive until every wheel is aligned ("steer first, then drive") cuts that to about 0.004 m/s. Reproduce it with `python tools/simulate.py`.

To watch it in RViz (kinematic model only, no physics):

```bash
ros2 launch rover_steering sim.launch.py
# then publish steering_mode / cmd_vel as above, or use teleop_twist_keyboard
# RViz: fixed frame "odom", add TF and the odom topic
```

## Tests

```bash
python -m pytest -q
```

38 tests cover: straight and reverse driving, zero command, Ackermann geometry (rear straight, inner > outer, all wheel axes meeting at one point on the rear axle), 4-wheel counter-steer symmetry, crab parallelism, pivot tangency, angle limits, speed saturation and input validation, forward/inverse kinematics round-trip, and the simulator (distance, in-place pivot, diagonal crab, steer-first gating). CI runs them on every push.

## Status and roadmap

- [x] Kinematics core, unit tested
- [x] ROS 2 node, launch file, parameters, watchdog
- [x] Kinematic simulator with steering slew and steer-first gating, unit tested
- [x] `sim_node` (odometry + TF) for RViz
- [ ] Test `steering_node` and `sim_node` end to end in a ROS 2 Humble workspace (neither has been run yet)
- [ ] Gazebo simulation with a six-wheel model and `ros2_control` steering/drive controllers
- [ ] Steer-first gating on the real controller (needs steering-angle feedback; currently only in the simulator)
- [ ] Rocker-bogie suspension model and wheel-slip analysis
- [ ] Hardware interface to the rover's ESP32 controllers
- [ ] Odometry from wheel feedback

## Regenerate the diagram

```bash
pip install matplotlib && python tools/plot_modes.py
```

MIT licensed.
