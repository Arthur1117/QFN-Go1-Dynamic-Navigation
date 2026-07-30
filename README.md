# QFN-Go1-Dynamic-Navigation

Predictive dynamic-obstacle navigation for the Unitree Go1 robot using ROS 2 Humble, Nav2 MPPI, Gazebo Classic, multi-model trajectory prediction, time-indexed risk evaluation, and monotonic crossing commitment.

基于 ROS 2 Humble、Nav2 MPPI 与 Gazebo Classic 的 Unitree Go1 动态障碍预测避障与自主巡航项目。

---

## Project Overview

This project studies autonomous navigation for a Unitree Go1 robot in a dense dynamic-obstacle environment.

The final demonstration system integrates:

- NavFn global path planning
- Nav2 MPPI local trajectory optimization
- LiDAR-based obstacle extraction and tracking
- CV / CA / STOP / REV multi-model trajectory prediction
- Time-indexed dynamic risk evaluation
- Monotonic crossing commitment
- Route-aware canonical-target handoff
- Navigation recovery behaviors
- A dedicated seven-dynamic-obstacle showcase environment

The final validated result is a simulation demonstration.

---

## Final Version

**Official release:** `QFN Showcase Demo V2-R1`

| Item | Value |
|---|---|
| Final commit | `df04837602a729b750e4fcc60001e78d7dfecd7a` |
| Final tag | `qfn-showcase-demo-v2-r1-reliable-7obs-20260729` |
| Frozen branch | `final-submission-demo-v2-r1` |
| Default branch | `main` |
| Repository | `Arthur1117/QFN-Go1-Dynamic-Navigation` |

The frozen branch and official tag preserve the exact final demonstration snapshot.

The `main` branch may contain later documentation-only improvements. The official algorithm version remains fixed by the tag above.

---

## Main Features

### Seven-Obstacle Showcase

The dedicated Showcase V3 environment contains seven independently moving obstacles with different motion directions and speeds.

The spawning process was improved to provide reliable sequential generation before navigation begins.

### NavFn Global Planning

NavFn generates the global reference path using the static map.

The final stable architecture keeps dynamic obstacles out of the global costmap to avoid repeated global-path oscillation caused by moving objects.

### Nav2 MPPI Local Control

The MPPI controller performs local trajectory sampling and optimization using a differential-drive motion model.

Final main parameters include:

| Parameter | Value |
|---|---:|
| Controller frequency | 20 Hz |
| Time steps | 72 |
| Model time step | 0.05 s |
| MPPI prediction horizon | 3.6 s |
| Batch size | 1200 |
| Maximum linear velocity | 0.45 m/s |
| Maximum angular velocity | 1.10 rad/s |

### Multi-Model Motion Prediction

The prediction module evaluates four motion hypotheses for the current canonical dynamic target:

- **CV**: constant velocity
- **CA**: constant acceleration
- **STOP**: stopping behavior
- **REV**: reverse motion

The model weights are updated online according to observed motion.

### Time-Indexed Dynamic Risk

The custom `DynamicRiskCritic` compares sampled robot trajectories with predicted obstacle trajectories over future time steps.

This provides spatiotemporal risk evaluation inside the MPPI optimization process instead of relying only on instantaneous obstacle distance.

### Monotonic Crossing Commitment

The crossing commitment mechanism reduces:

- repeated forward-backward switching
- large unnecessary retreats
- 180-degree reversals
- hesitation during dynamic-obstacle crossing

### Recovery Chain

The final navigation behavior tree includes:

- BackUp
- Spin
- Wait
- Local costmap clearing
- Global costmap clearing
- Replanning

---

## Validated Environment

| Component | Version / Configuration |
|---|---|
| Operating system | Ubuntu 22.04 LTS |
| ROS | ROS 2 Humble Hawksbill |
| Simulator | Gazebo Classic 11 |
| Navigation framework | Nav2 |
| Robot | Unitree Go1 simulation |
| Main sensor interface | 2D LaserScan on `/scan` |

CUDA is not required for the final navigation demonstration.

---

## Repository Structure

```text
QFN-Go1-Dynamic-Navigation/
├── baselines/
│   └── Frozen baseline and version records
├── src/
│   └── QFN ROS 2 packages
├── tools/
│   └── Showcase and environment generation tools
├── .gitignore
├── S5N3_ROLLBACK_SELECTED.txt
└── README.md
```

Important packages and modules include:

- `qfn_worlds`
- `qfn_maps`
- `qfn_dynamic_obstacles`
- `qfn_mppi_dynamic_critic`

---

## External Dependencies

This repository contains the QFN project code but does not include every external Go1 simulation and perception dependency.

The validated setup also uses external workspaces such as:

```text
~/go1_sim_ws
~/go1_dynamic_perception_ws
```

Required software includes:

- ROS 2 Humble
- Nav2
- Gazebo Classic
- Unitree Go1 simulation packages
- obstacle extraction and tracking dependencies
- `colcon`

Dependency workspace paths may need to be changed on another computer.

---

## Build

From the repository root:

```bash
source /opt/ros/humble/setup.bash
source ~/go1_sim_ws/install/setup.bash
source ~/go1_dynamic_perception_ws/install/setup.bash

colcon build --symlink-install

source install/setup.bash
```

---

## Final Demonstration Procedure

Use four terminals.

### Terminal 1 — Simulation, Go1, RViz, and Seven Obstacles

```bash
source /opt/ros/humble/setup.bash
source ~/go1_sim_ws/install/setup.bash
source <QFN_REPO_PATH>/install/setup.bash

ros2 launch qfn_worlds \
  qfn_showcase_v3_simulation_7.launch.py
```

Wait until:

- Gazebo is fully loaded
- Go1 is generated correctly
- RViz is available
- all seven dynamic obstacles are moving

### Terminal 2 — Go1 Low-Level Control

```bash
cd ~/go1_sim_ws

source /opt/ros/humble/setup.bash
source ~/go1_sim_ws/install/setup.bash

sudo ip link set lo multicast on
sudo ip route add 224.0.0.0/4 dev lo 2>/dev/null || true

export LCM_DEFAULT_URL='udpm://239.255.76.67:7667?ttl=1'

ros2 run unitree_guide2 junior_ctrl
```

Press `2` to enter fixed stand.

After Nav2 is active, press `5` to enter move-base mode.

### Terminal 3 — Final Navigation System

```bash
source /opt/ros/humble/setup.bash
source ~/go1_sim_ws/install/setup.bash
source ~/go1_dynamic_perception_ws/install/setup.bash
source <QFN_REPO_PATH>/install/setup.bash

ros2 launch qfn_maps \
  qfn_navigation_showcase_v3_candidate_v2_r1.launch.py
```

Wait for:

```text
Managed nodes are active
```

The final controller critic list should include:

```text
PathAlignCritic
PathFollowCritic
PathAngleCritic
DynamicRiskCritic
```

It should not include `AdaptivePathAlignCritic`, which belongs to a later experimental branch.

### Terminal 4 — Runtime Verification

```bash
source /opt/ros/humble/setup.bash
source ~/go1_sim_ws/install/setup.bash
source ~/go1_dynamic_perception_ws/install/setup.bash
source <QFN_REPO_PATH>/install/setup.bash

ros2 param get \
  /controller_server \
  FollowPath.critics
```

A navigation goal can then be sent from RViz to the upper-right area of the Showcase V3 map.

---

## Safe Shutdown

After navigation:

1. Cancel the active navigation goal.
2. Press `2` in `junior_ctrl` to return Go1 to fixed stand.
3. Stop Terminal 4.
4. Stop Terminal 3.
5. Stop Terminal 2.
6. Stop Terminal 1 last.

---

## Results

The final result workbook is attached to the GitHub Release:

```text
QFN项目三_最终结果统计_DemoV2R1.xlsx
```

It contains:

- implementation and competition metrics
- configured and measured performance values
- MPPI and costmap parameters
- version comparison
- experimental conclusions
- final delivery checklist

Release page:

```text
https://github.com/Arthur1117/QFN-Go1-Dynamic-Navigation/releases
```

---

## Research Experiments

Several later research branches explored additional mechanisms, including:

- static-confirmed global replanning
- replanning-aware commitment
- adaptive MPPI path-alignment relaxation

These experiments produced useful research conclusions but did not surpass Demo V2-R1 in end-to-end reliability.

Therefore, they were not promoted to the final demonstration version.

---

## Known Limitations

- The final predictive control chain focuses on one canonical dynamic target at a time.
- Other obstacles are mainly handled through the local LaserScan costmap.
- Extreme multi-obstacle timing can still produce collision risk.
- The final validated result is a simulation demonstration rather than a completed real-robot deployment.
- External Go1 simulation and perception dependencies are not fully included in this repository.

---

## Release

Official release:

```text
QFN Showcase Demo V2-R1
```

Official tag:

```text
qfn-showcase-demo-v2-r1-reliable-7obs-20260729
```

The release includes the final result Excel workbook and GitHub-generated source-code archives.

---

## Author

GitHub: [Arthur1117](https://github.com/Arthur1117)
