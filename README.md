# [LocomanipController](https://github.com/isri-aist/LocomanipController)
Humanoid loco-manipulation controller

[![CI](https://github.com/isri-aist/LocomanipController/actions/workflows/ci.yaml/badge.svg)](https://github.com/isri-aist/LocomanipController/actions/workflows/ci.yaml)
[![Documentation](https://img.shields.io/badge/doxygen-online-brightgreen?logo=read-the-docs&style=flat)](https://isri-aist.github.io/LocomanipController/)
[![LICENSE](https://img.shields.io/github/license/isri-aist/LocomanipController)](https://github.com/isri-aist/LocomanipController/blob/master/LICENSE)

https://user-images.githubusercontent.com/6636600/213716066-9f17af4c-4c75-44f7-be30-eb9ba92f4103.mp4

https://user-images.githubusercontent.com/6636600/209670856-4ebf4456-9cf0-483e-8f41-db9ce55c9795.mp4

## Features
- Completely open source! (controller framework: mc_rtc, simulator: Choreonoid, sample robot model: JVRC1)
- Accepts commands for trajectory and velocity of a loco-manipulation object.
- Considers object manipulation forces on the hands in the balance control during loco-manipulation.
- Automated management with CI: Dynamics simulation is run on CI to verify loco-manipulation.

## Motion datastore API

Waypoint pushing exposes `Locomanip::setMotionScale(double)` with values in
`[0, 1]`: one follows the normal route and zero requests a hold. Commands apply
only with both hands in Hold. The controller retains an active footstep and
decelerates the object reference continuously before holding or rebuilding the
remaining route. A held state prevents the FSM from releasing the object.
The final waypoint is preserved; a hold does not count as task completion.

`Locomanip::motionScale` and `Locomanip::motionState` report the applied
scale and transition state (`0`: following, `1`: braking, `2`: holding). This interface
does not override the separate velocity mode. Ordinary requests use a 0.25-second low-pass filter,
a 0.1 deadband, 0.05 target bins and 0.5 seconds of stable intent. After
resuming, ordinary changes wait through the one-second lead-in and two seconds
of motion. Explicit zero requests bypass filtering and this waiting period. Releasing
an explicit hold also bypasses filter delay; the resumed route is protected
again before accepting ordinary speed changes.

`Locomanip::motionRequestScale`, `motionFilteredScale` and `motionRequestDelay`
report accepted intent, filtered intent and remaining request delay.
`Locomanip::motionStopCount` counts actual braking starts and resets each
episode; it enables event costs without inferring edges from sampled states.

The `motion_stop` CTest checks reference continuity, zero held velocity and
restart speed/acceleration bounds for cubic and bang-bang interpolation.

## Technical details
This controller is a simple extension of [BaselineWalkingController](https://github.com/isri-aist/BaselineWalkingController) for loco-manipulation.  
For more information on walking control, see [BaselineWalkingController](https://github.com/isri-aist/BaselineWalkingController).  
For more information on the balance control in loco-manipulation considering object manipulation forces, please see the following paper:
- M Murooka, et al. Humanoid loco-Manipulations pattern generation and stabilization control. RA-Letters, 2021. [(available here)](https://hal.science/hal-03425667)

## Install

### Requirements
- Compiler supporting C++17
- Tested with `Ubuntu 20.04 / ROS Noetic` and `Ubuntu 18.04 / ROS Melodic`

### Dependencies
This package depends on
- [mc_rtc](https://jrl-umi3218.github.io/mc_rtc)

This package also depends on the following packages. However, manual installation is unnecessary when this package is installed using `wstool` as described in [Controller installation](#controller-installation).
- [QpSolverCollection](https://github.com/isri-aist/QpSolverCollection)
- [ForceControlCollection](https://github.com/isri-aist/ForceControlCollection)
- [TrajectoryCollection](https://github.com/isri-aist/TrajectoryCollection)
- [NMPC](https://github.com/isri-aist/NMPC)
- [CentroidalControlCollection](https://github.com/isri-aist/CentroidalControlCollection)
- [BaselineWalkingController](https://github.com/isri-aist/BaselineWalkingController)
- [CnoidRosUtils](https://github.com/isri-aist/CnoidRosUtils) (Only for Choreonoid simulation)

### Preparation
1. (Skip if ROS is already installed.) Install ROS. See [here](http://wiki.ros.org/ROS/Installation) for details.
```bash
$ export ROS_DISTRO=melodic
$ sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
$ wget http://packages.ros.org/ros.key -O - | sudo apt-key add -
$ sudo apt-get update
$ sudo apt-get install ros-${ROS_DISTRO}-ros-base python-catkin-tools python-rosdep
```

2. (Skip if mc_rtc is already installed.) Install mc_rtc. See [here](https://jrl-umi3218.github.io/mc_rtc/tutorials/introduction/installation-guide.html) for details.
```bash
$ curl -1sLf 'https://dl.cloudsmith.io/public/mc-rtc/stable/setup.deb.sh' | sudo -E bash
$ sudo apt-get install libmc-rtc-dev mc-rtc-utils mc-state-observation jvrc-choreonoid libcnoid-dev ros-${ROS_DISTRO}-mc-rtc-plugin ros-${ROS_DISTRO}-mc-rtc-rviz-panel libeigen-qld-dev
```

### Controller installation
1. Setup catkin workspace.
```bash
$ mkdir -p ~/ros/ws_lmc/src
$ cd ~/ros/ws_lmc
$ wstool init src
$ wstool set -t src isri-aist/LocomanipController https://github.com/isri-aist/LocomanipController --git -y
$ wstool update -t src isri-aist/LocomanipController
$ wstool merge -t src src/isri-aist/LocomanipController/depends.rosinstall
$ wstool update -t src
```

2. Install dependent packages.
```bash
$ source /opt/ros/${ROS_DISTRO}/setup.bash
$ rosdep install -y -r --from-paths src --ignore-src
```

3. Build a package.
```bash
$ catkin build locomanip_controller -DCMAKE_BUILD_TYPE=RelWithDebInfo -DENABLE_QLD=ON --catkin-make-args all tests
```

4. Setup controller
```bash
$ mkdir -p ~/.config/mc_rtc/controllers
$ cp ~/ros/ws_lmc/src/isri-aist/LocomanipController/etc/mc_rtc.yaml ~/.config/mc_rtc/mc_rtc.yaml
```

5. Setup motion configuration file (optional)
```bash
$ roscd locomanip_controller
$ cp .github/workflows/config/PushCartWaypoint.yaml ~/.config/mc_rtc/controllers/LocomanipController.yaml
```

### Simulation execution

`./build_and_run` starts the MuJoCo cart demo with continuous stepping and `LMC/G1`.
Before running it, install [mc_g1](https://github.com/bastien-muraccioli/mc_g1) and
[g1_description](https://github.com/bastien-muraccioli/g1_description), and install
the MuJoCo model and PD gains from [g1_mj_description](https://github.com/bastien-muraccioli/g1_mj_description).
The default `LMC/G1` uses mc_g1's `G1` alias for the 29-DoF rev 1.0 model.
`LMC/G1_37.4kg` is the same model with its links scaled to the real robot's 37.4 kg
(the URDF has 33.3 kg); only the controller sees the extra weight, MuJoCo keeps its own model.

Pass `--robot HRP5P` or `--robot JVRC1` to select another installed robot.
Append `--step-by-step` to start paused. `./build_and_run --robot HRP5P --step-by-step` combines both options.
Pass `--cart-mass KG` to set the simulated cart's mass (CMake `MUJOCO_CART_MASS`); the
controller's `Cart.urdf` keeps its own, so the load stays unknown to it. Without the
option the cart has `mujoco/model/Cart.xml`'s mass.

#### G1 cart mass sweep

The 2026-12-03 headless MuJoCo sweep used the shipped `LMC/G1` 29-DoF rev 1.0
profile, including position-offset torque feedforward and DCM feedback. The cart
mass was matched between the simulated model and the controller URDF for each
trial. The cart geometry, inertia, friction, and push trajectory were held fixed.

A fall was recorded when the ground-truth pelvis height dropped below 0.45 m
or the pelvis tilted more than 45° from vertical. Upright trials ran for 85 s
of simulated time, including the push, release, and settling period.

The sweep covered 10–30 kg in 2 kg steps, then 20–22 kg in 0.25 kg steps. Across
20 trials at 18 masses, the observed upright cutoff was **21.00–21.25 kg**.
The two trials at each boundary mass produced the same result.

| Cart mass | Upright outcome | Minimum pelvis height | Maximum pelvis tilt |
| ---: | --- | ---: | ---: |
| 21.00 kg | Stayed upright for 85 s in both trials | 0.734 m | 7.0° |
| 21.25 kg | Fell at 12.30 s in both trials | 0.044 m | 91.2° |

#### Choreonoid

```bash
# Terminal 1
$ source ~/ros/ws_lmc/devel/setup.bash
$ roscore
# Terminal 2
$ source ~/ros/ws_lmc/devel/setup.bash
$ roscd locomanip_controller/cnoid/project/
$ /usr/share/hrpsys/samples/JVRC1/clear-omninames.sh
$ choreonoid LMC_JVRC1_Cart.cnoid --start-simulation
# Terminal 3
$ source ~/ros/ws_lmc/devel/setup.bash
$ roslaunch locomanip_controller display.launch
```
