# RMP-Nav

Reactive local navigation for differential-drive ground robots using **Riemannian Motion Policies (RMPs)** over a **hierarchical wavemap occupancy map**, built for autonomous exploration in ROS 2.

RMP-Nav is developed and evaluated in the **CMU Autonomous Exploration Development Environment (AEDE)**, where it replaces AEDE's local planner and path follower. It takes waypoints from an exploration planner (for example TARE), builds a local multi-resolution map from LiDAR, and produces velocity commands that drive the robot towards the waypoint while avoiding obstacles. All of this happens in a single reactive control loop, with no path search.

The method is described in our article in *Results in Engineering* (2026): **[read the paper](https://www.sciencedirect.com/science/article/pii/S2590123026056586)**.

---

## Contents

- [Publication](#publication)
- [Scientific contribution](#scientific-contribution)
- [System architecture](#system-architecture)
- [Requirements](#requirements)
- [Installation](#installation)
- [Quick start](#quick-start)
- [Configuration](#configuration)
- [ROS 2 interfaces](#ros-2-interfaces)
- [Tests](#tests)
- [Limitations](#limitations)
- [Citation](#citation)
- [Acknowledgements and licensing](#acknowledgements-and-licensing)

---

## Publication

RMP-Nav is the implementation accompanying the article published in *Results in Engineering* (Elsevier, 2026), available open access at
<https://www.sciencedirect.com/science/article/pii/S2590123026056586>.
See [Citation](#citation) for how to cite it.

## Scientific contribution

RMPs [1] combine several motion policies (acceleration fields, each paired with a Riemannian metric) into one geometrically consistent command. Waverider [2] showed that RMP obstacle avoidance can work directly on the hierarchical, multi-resolution structure of a wavemap map [3], but it was formulated for holonomic aerial vehicles.

RMP-Nav adapts this formulation to **non-holonomic ground robots** that explore unknown environments:

- **SE(2) body-frame formulation.** The policies are evaluated in the robot's sensor frame on the configuration `[x, y, yaw]`. Goal attraction is evaluated in R³ and pulled into SE(2), and a heading policy acts on the yaw axis only.
- **Look-ahead point geometry.** Obstacle avoidance is evaluated at a virtual point at distance *L* ahead of the robot (`BodyToLookaheadPoint`, Jacobian `[[1,0,0],[0,1,L]]`). A lateral repulsive force on that point becomes a yaw torque, so a robot that cannot move sideways can still steer away from obstacles.
- **Non-holonomic integration.** The combined acceleration is integrated with a trapezoidal rule. At every step the velocity is projected onto the current heading, keeping its sign so the robot can also reverse. The result is converted to a forward speed and yaw rate.
- **Multi-resolution obstacle policy.** Occupied wavemap cells are extracted per resolution level. Each level contributes a repulsive term, a velocity damper and a distance-weighted metric, all evaluated with an influence radius that grows with the level.
- **Slope-aware ground removal.** The ground plane used during obstacle extraction follows the robot's current orientation, so sloped terrain is not mistaken for an obstacle.
- **Exploration integration.** The planner tracks the waypoints of an exploration planner directly. It rotates in place when the waypoint lies far to the side or behind the robot.

## System architecture

<p align="center">
  <img src="docs/rmp_nav_system.png" alt="RMP-Nav system overview: LiDAR to wavemap hierarchical mapping, adaptive obstacle extraction, RMP aggregation of goal, obstacle and yaw policies, SE(2) non-holonomic integrator and robot motion control" width="100%">
</p>
<p align="center"><em>RMP-Nav system overview (<a href="docs/rmp_nav_system.pdf">PDF</a>). LiDAR scans are fused into a hierarchical wavemap; adaptive obstacle extraction yields coarse far-field and fine near-field obstacles; goal attraction, obstacle repulsion and yaw policies are blended in the RMP aggregation layer; the SE(2) non-holonomic integrator turns the total acceleration into linear and angular velocity commands. Waypoints come from the TARE frontier exploration planner.</em></p>

| Package | Role |
|---|---|
| `rmpcpp` | Header-only RMP core: policy values, pull-back and combination, geometries, SE(3) state and the non-holonomic trapezoidal integrator. |
| `rmp_explore_planner` | Policy library: goal, yaw and multi-resolution obstacle-avoidance policies, plus the SE(2) and look-ahead geometries. Includes the unit tests. |
| `rmp_wavemap_node` | Mapping node: integrates point clouds into a local wavemap map, crops/prunes it, extracts obstacle cells and publishes them for the planner. |
| `rmp_planner_ros` | Planner node: runs the RMP control loop and publishes velocity commands. Also holds the launch files and parameter presets. |
| `rmp_msgs` | `ObstacleCells` message exchanged between mapping and planning. |

The planner runs its control loop in a dedicated thread at `1 / control_period` (50 Hz by default). Each cycle integrates the combined policy over one control period in steps of `integrator_step_size`. The mapping node integrates point clouds at up to 30 Hz and publishes obstacles at 20 Hz.

## Requirements

- Ubuntu 22.04 with **ROS 2 Humble**
- Eigen 3, PCL, glog (installed through `rosdep`)
- **wavemap C++ library, v2.x** ([ethz-asl/wavemap](https://github.com/ethz-asl/wavemap)). The code uses the v2 `wavemap/core` and `wavemap/pipeline` API.
- **CMU Autonomous Exploration Development Environment (AEDE)**, `humble` branch ([project page](https://www.cmu-exploration.com), [repository](https://github.com/HongbiaoZ/autonomous_exploration_development_environment)). It provides the simulated robot and environments, state estimation, the `/sensor_scan` point cloud, the TF tree and the vehicle that executes `/cmd_vel`.
- An exploration planner that publishes `/way_point`, such as [TARE](https://github.com/caochao39/tare_planner) (`humble-jazzy` branch).

## Installation

### 1. Install wavemap

wavemap's C++ library is ROS-agnostic and installs as a standard CMake package:

```bash
sudo apt install libeigen3-dev libgoogle-glog-dev libboost-dev
git clone https://github.com/ethz-asl/wavemap.git ~/wavemap
cd ~/wavemap && git checkout v2.2.1
cmake -S library/cpp -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
sudo cmake --install build
```

### 2. Set up AEDE

AEDE is its own colcon workspace. Clone its `humble` branch, build it and download the simulation environments (see the [project page](https://www.cmu-exploration.com) for full details):

```bash
git clone -b humble https://github.com/HongbiaoZ/autonomous_exploration_development_environment.git ~/autonomous_exploration_development_environment
cd ~/autonomous_exploration_development_environment
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
./src/vehicle_simulator/mesh/download_environments.sh
```

**Disable AEDE's local planner.** Each AEDE system launch file (`src/vehicle_simulator/launch/system_<environment>.launch`) starts `local_planner.launch`, whose `localPlanner` and `pathFollower` nodes also publish `/cmd_vel`. In the launch file of each environment you use, comment out this line:

```python
  ld.add_action(start_local_planner)
```

RMP-Nav publishes the same static `sensor → vehicle` and `sensor → camera` transforms that `local_planner.launch` provided, with identical arguments. With `--symlink-install`, the edit takes effect without rebuilding; otherwise run `colcon build` again.

### 3. Set up TARE (exploration planner)

```bash
git clone -b humble-jazzy https://github.com/caochao39/tare_planner.git ~/tare_planner
cd ~/tare_planner
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 4. Build RMP-Nav

```bash
mkdir -p ~/rmp_nav_ws/src && cd ~/rmp_nav_ws/src
git clone https://github.com/MarwanZaghloul/rmp-nav.git
cd ~/rmp_nav_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Quick start

Run each command in its own terminal. Each workspace's `setup.bash` must be sourced in its terminal. The example uses the AEDE `garage` environment; `campus` and `forest` work the same way with their matching presets.

```bash
# Terminal 1: AEDE simulation (local planner disabled, see Installation)
source ~/autonomous_exploration_development_environment/install/setup.bash
ros2 launch vehicle_simulator system_garage.launch

# Terminal 2: RMP-Nav with the garage tuning
source ~/rmp_nav_ws/install/setup.bash
ros2 launch rmp_planner_ros rmp_nav.launch.py \
  planner_params_file:=$(ros2 pkg prefix rmp_planner_ros)/share/rmp_planner_ros/config/environments/garage.yaml

# Terminal 3: TARE exploration planner
source ~/tare_planner/install/setup.bash
ros2 launch tare_planner explore_garage.launch
```

`rmp_nav.launch.py` starts the mapping node and the planner and publishes the static transforms AEDE's local planner used to provide. If another node already publishes those transforms, pass `publish_static_tf:=false`. Without `planner_params_file`, the default tuning in `config/rmp_planner_params.yaml` is used.

Run the components separately:

```bash
ros2 launch rmp_wavemap_node wavemap_node.launch.py
ros2 launch rmp_planner_ros rmp_planner.launch.py
```

**RViz.** Add `/wavemap_obstacles_markers` (extracted obstacle cells) and `/policy` (robot, goal and per-policy force arrows) as `MarkerArray` displays, with fixed frame `map`.

**Verbose output.** Normal operation only logs startup, state changes and faults. Per-cycle diagnostics are available at debug level:

```bash
ros2 run rmp_wavemap_node wavemap_node --ros-args --log-level wavemap_node:=debug
```

## Configuration

Planner parameters live in `rmp_planner_ros/config/rmp_planner_params.yaml`. Presets for the AEDE `campus`, `forest` and `garage` environments are in `config/environments/`. Policy gains can be changed at runtime with `ros2 param set /rmp_explore_planner <name> <value>`.

| Parameter | Default | Description |
|---|---|---|
| `control_period` | 0.02 s | Control loop period (command rate) |
| `integrator_step_size` | 0.001 s | Integration step within one control period |
| `lookahead_distance` | 1.5 m | Distance of the look-ahead point used for obstacle avoidance |
| `max_linear_speed` / `max_angular_speed` | 2.0 m/s / 0.5 rad/s | Command limits |
| `turn_in_place_when_goal_behind` | true | Stop forward motion when the goal bearing exceeds the threshold |
| `turn_in_place_yaw_threshold_rad` | 1.2 rad | Bearing threshold for turning in place |
| `goal_policy_params.{alpha, beta, c, a}` | 50, 40, 0.5, 100 | Goal attraction gain, damping, softmax smoothing, metric weight |
| `goal_policy_params.disable_attractor_near_goal` | true | Attenuate attraction within 1 m of the goal (lower bound 0.3) |
| `yaw_policy_params.{alpha, beta, c, a}` | 15, 10, 0.5, 15 | Heading gain, damping, softmax smoothing, metric weight |
| `yaw_policy_params.angle_forward` | 0.0 rad | Heading offset relative to the goal bearing |
| `map_obstacles_policy_params.r` | 2.0 m | Minimum influence radius of obstacles |
| `map_obstacles_policy_params.{eta_rep, eta_damp}` | 50, 140 | Repulsion and damping gains |
| `map_obstacles_policy_params.{enable_repulsor, enable_damper}` | true | Enable the repulsive and damping terms |
| `robot_state_topic` / `twist_command_topic` | `state_estimation` / `cmd_vel` | Input odometry and output command topics |
| `tf_lookup_delay`, `tf_lookup_retry_period`, `tf_lookup_max_time` | 0.05 / 0.02 / 0.25 s | TF lookup timing |
| `publish_debug_visuals_every_n_iterations` | 5 | Rate divider for `/policy` markers |

Mapping parameters (`rmp_wavemap_node/config/wavemap_node.yaml`):

| Parameter | Default | Description |
|---|---|---|
| `map_frame` | `map` | World frame |
| `sensor_frame` / `robot_frame` | `sensor_at_scan` | Point cloud frame / frame used as robot position |
| `min_range` / `max_range` | 0.2 / 10.0 m | LiDAR range filter |
| `ground_height` | 0.75 m | Sensor height above ground (ground removal) |
| `occupancy_threshold` | 0.1 | Log-odds threshold for obstacle cells |
| `obstacle_radius` | 6.0 m | Radius around the robot for obstacle extraction |
| `crop_radius` | 15.0 m | Local map radius; blocks further away are removed |

## ROS 2 interfaces

**`rmp_explore_planner`** (executable `rmp_planner_node`)

| Direction | Topic | Type | Notes |
|---|---|---|---|
| Sub | `state_estimation` | `nav_msgs/Odometry` | Pose in `map`, twist in the sensor frame |
| Sub | `/way_point` | `geometry_msgs/PointStamped` | Goal in `map` |
| Sub | `/wavemap_obstacles` | `rmp_msgs/ObstacleCells` | Obstacle cells in `sensor` |
| Pub | `cmd_vel` | `geometry_msgs/TwistStamped` | Forward speed and yaw rate, frame `vehicle` |
| Pub | `/policy` | `visualization_msgs/MarkerArray` | Policy visualization |

**`wavemap_node`** (executable `wavemap_node`)

| Direction | Topic | Type | Notes |
|---|---|---|---|
| Sub | `/sensor_scan` | `sensor_msgs/PointCloud2` | LiDAR scan in `sensor_frame` |
| Pub | `/wavemap_obstacles` | `rmp_msgs/ObstacleCells` | Obstacle cells in `sensor` |
| Pub | `/wavemap_obstacles_markers` | `visualization_msgs/MarkerArray` | Obstacle cells in `map` (built only when subscribed) |

**Required TF.** `map → sensor` (planner state and goal transformation, obstacle output, map cropping) and `map → sensor_at_scan` (point cloud integration). AEDE provides both, along with `/state_estimation`, `/sensor_scan` and the vehicle that executes `/cmd_vel`; TARE publishes `/way_point`. Topic names can be remapped in the launch files.

**`rmp_msgs/ObstacleCells`**: `header`, `cell_widths[]` (cell width per resolution level), `centers[]` (flattened cell centers), `level_indices[]` (resolution level of each center).

## Tests

Unit tests in `rmp_explore_planner` cover the goal, yaw and obstacle policies, the look-ahead and SE(2) geometries, and the non-holonomic integrator:

```bash
colcon test --packages-select rmp_explore_planner
colcon test-result --verbose
```

## Limitations

- Designed for differential-drive robots and the AEDE frame conventions (`map`, `sensor`, `vehicle`). Frame names are fixed in the code.
- The LiDAR projection model is fixed to a spinning LiDAR with a ±15° vertical field of view (256 × 32 range image, e.g. Velodyne VLP-16). The map uses 0.4 m cells and tree height 4.
- Obstacles are considered within a fixed height band of the sensor frame (0.1–0.75 m). By default only the finest map level within `obstacle_radius` is extracted.
- As a purely reactive planner, RMP-Nav can stop in local minima (for example dead ends). It relies on the exploration planner for global guidance.
- The wavemap C++ library has no official ROS 2 package; it must be installed separately (see [Installation](#installation)).

## Citation

If you use RMP-Nav in your research, please cite the accompanying article in *Results in Engineering* (2026):
<https://www.sciencedirect.com/science/article/pii/S2590123026056586>. The article page provides ready-made BibTeX and RIS exports.

To cite the software itself, use `CITATION.cff` or:

```bibtex
@software{zaghloul_rmp_nav,
  author = {Zaghloul, Marwan},
  title  = {{RMP-Nav}: Riemannian Motion Policy Navigation for Autonomous Exploration with Differential-Drive Robots},
  url    = {https://github.com/MarwanZaghloul/rmp-nav}
}
```

Please also cite the works RMP-Nav builds on:

1. N. Ratliff, J. Issac, D. Kappler, S. Birchfield, D. Fox. *Riemannian Motion Policies*. arXiv:1801.02854, 2018.
2. V. Reijgwart, M. Pantic, R. Siegwart, L. Ott. *Waverider: Leveraging Hierarchical, Multi-Resolution Maps for Efficient and Reactive Obstacle Avoidance*. ICRA 2024.
3. V. Reijgwart, C. Cadena, R. Siegwart, L. Ott. *Efficient volumetric mapping of multi-scale environments using wavelet-based compression*. RSS 2023.
4. C. Cao, H. Zhu, F. Yang, Y. Xia, H. Choset, J. Oh, J. Zhang. *Autonomous Exploration Development Environment and the Planning Algorithms*. IEEE ICRA 2022. (AEDE)
5. C. Cao, H. Zhu, Z. Ren, H. Choset, J. Zhang. *Representation Granularity Enables Time-Efficient Autonomous Exploration in Large, Complex Worlds*. Science Robotics, vol. 8, no. 80, 2023. (TARE)

## Acknowledgements and licensing

RMP-Nav is released under the **GNU General Public License v3.0 or later** (see `LICENSE`).

- `rmpcpp` is derived from **RMPCPP** by Michael Pantic (ETH Zurich), distributed under the GPL v3; its original copyright headers are preserved. The integrator was modified to enforce the non-holonomic constraint.
- The goal, yaw and multi-resolution obstacle policies and the obstacle filter are adapted from **waverider** (Reijgwart, Pantic et al., ETH Zurich Autonomous Systems Lab).
- The map cropping operation is a ROS 2 port of the corresponding operation in **wavemap_ros**. Mapping uses the **wavemap** library (ETH Zurich), which is installed separately and is not distributed with this repository.
- RMP-Nav is developed and evaluated with the **CMU Autonomous Exploration Development Environment (AEDE)** and the **TARE** exploration planner (Cao, Zhu, Zhang et al., Carnegie Mellon University). They are not distributed with this repository; see [Installation](#installation).
