# Setup

How I got PX4 SITL + Gazebo + ROS 2 running, on Windows 11 with WSL2 (Ubuntu 22.04.5).
These are the commands that worked, in order. Everything is pinned to fixed tags, for the
reasons in [ADR-0002](../docs/decisions/0002-dev-environment-and-px4-pin.md).

## Versions

| Component | Ref |
|---|---|
| Ubuntu (WSL2) | 22.04.5 |
| ROS 2 | Humble |
| PX4-Autopilot | tag `v1.17.0` |
| px4_msgs | tag `v1.17.0` |
| Gazebo Sim | 8.14.0 (Harmonic) |
| Micro XRCE-DDS Agent | v3.0.1 |
| ros_gz bridge | `ros-humble-ros-gzharmonic` 0.244.12 |

PX4 and px4_msgs must be on the *same* tag. If they drift apart the topics still tick, but
fields can decode to the wrong values and nothing warns you.

## Prerequisites

Install WSL2 with Ubuntu 22.04 from Windows (`wsl --install -d Ubuntu-22.04`), then inside it:

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y git build-essential cmake python3-pip g++-12
```

`g++-12` is not optional: 22.04 ships GCC 11 by default, which has no `<expected>`, and the
packages here are C++23.

ROS 2 Humble goes in from the ROS apt repository at `packages.ros.org` (`ros-humble-desktop`).
Install it before the PX4 step below. Gazebo Harmonic arrives with the PX4 toolchain script.

## PX4 and Gazebo

```bash
git clone https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
cd ~/PX4-Autopilot
git checkout v1.17.0
git submodule update --init --recursive
bash ./Tools/setup/ubuntu.sh          # toolchain + gz; re-open the shell afterwards
```

Build and launch the x500 quadcopter in a headless world:

```bash
cd ~/PX4-Autopilot
HEADLESS=1 make px4_sitl gz_x500
```

The first build takes a while. It is up when the PX4 console prints `Ready for takeoff!`.

## Micro XRCE-DDS agent

The bridge between PX4's uORB topics and ROS 2. Second terminal:

```bash
MicroXRCEAgent udp4 -p 8888
```

It starts printing `create_topic` and `create_datawriter` lines as PX4 connects.

## ROS 2 workspace

Third terminal:

```bash
mkdir -p ~/px4_ros_ws/src && cd ~/px4_ros_ws/src
git clone https://github.com/PX4/px4_msgs.git
cd px4_msgs && git checkout v1.17.0
cd ~/px4_ros_ws && colcon build
```

Then in every new shell:

```bash
source /opt/ros/humble/setup.bash
source ~/px4_ros_ws/install/setup.bash
```

Check it:

```bash
ros2 pkg prefix px4_msgs     # prints a path, not "not found"
ros2 topic list              # ~67 topics, including /fmu/out/*
```

## Check it flies

In the PX4 console:

```
param set NAV_DLL_ACT 0
commander takeoff
```

It climbs to 2.5 m and holds. `commander land` brings it back down. The log reads
`Armed by internal command`, `Takeoff detected`, then `Landing detected` and
`Disarmed by landing`.

To see sensor data arriving over the bridge:

```bash
ros2 topic echo /fmu/out/vehicle_gps_position --qos-reliability best_effort --once
```

## Optical flow

The flow work uses the `x500_flow` airframe, which carries a downward camera and a lidar, in a
world with ground texture:

```bash
PX4_GZ_WORLD=baylands HEADLESS=1 make px4_sitl gz_x500_flow
```

Baylands comes from Gazebo Fuel, so the first launch downloads about 400 MB into `~/.gz/fuel`
and takes a few minutes. The reason for the world is [ADR-0003](../docs/decisions/0003-textured-world-for-optical-flow.md):
on the default world the flow sensor sees a blank grey plane and reads roughly a tenth of true
speed.

Neither the flow topics nor the barometer reach ROS 2 as the bridge ships. `dds_topics.yaml` in
`~/PX4-Autopilot/src/modules/uxrce_dds_client/` lists what gets bridged. Flow appears there only
under `subscriptions:`, which is the wrong direction, and `vehicle_air_data`, the barometer, is not
listed. Four entries go into `publications:`:

```yaml
  - topic: /fmu/out/vehicle_optical_flow_vel
    type: px4_msgs::msg::VehicleOpticalFlowVel

  - topic: /fmu/out/sensor_optical_flow
    type: px4_msgs::msg::SensorOpticalFlow

  - topic: /fmu/out/distance_sensor
    type: px4_msgs::msg::DistanceSensor

  - topic: /fmu/out/vehicle_air_data
    type: px4_msgs::msg::VehicleAirData
```

Then `make px4_sitl` again, since the file is read at build time and the bridge code is generated
from it. `px4_msgs` at `v1.17.0` already has all four message definitions, so it needs no
rebuild.

`vehicle_optical_flow_vel` is the one that matters: flow velocity in m/s, scaled by range and
compensated for rotation, published by the sensors module. There is also an
`estimator_optical_flow_vel`, which is EKF2's own view of the same thing and so not independent
of the estimator.

The airframe turns GPS off (`4021_gz_x500_flow` sets `SYS_HAS_GPS 0`, `SIM_GPS_USED 0`,
`EKF2_GPS_CTRL 0`), which is right for a flow-only demo and wrong here, since the point is to
compare flow against something else. Restore it once and save:

```
param set SYS_HAS_GPS 1
param set SIM_GPS_USED 10
param set EKF2_GPS_CTRL 7
param save
```

Saved values beat the airframe file, which sets defaults rather than values, so this survives
restarts. Reboot after saving: `SYS_HAS_GPS` is only read at boot.

## The camera

The flow camera is a Gazebo sensor. Its frames never become a uORB topic, so no amount of
editing `dds_topics.yaml` will bring them over: the XRCE-DDS agent only carries what PX4
publishes. They need a second bridge, from Gazebo transport straight into ROS 2.

```bash
sudo apt install -y ros-humble-ros-gzharmonic
```

The `gzharmonic` suffix is the whole point. `ros-humble-ros-gz-bridge` from `packages.ros.org`
is the same software built against Fortress, and a Fortress bridge does not share a transport
layer with a Harmonic simulator, so it connects to nothing and reports no error while doing it.
The suffixed package comes from the osrfoundation repository, the same one Gazebo itself
installs from.

The topic name is scoped to the world and to the spawned model, in the form
`/world/<world>/model/<model>/link/flow_link/sensor/flow_camera/image`, so it is not a constant
and changes if either changes. Ask Gazebo for it while the sim is up:

```bash
gz topic -l | grep flow_camera
```

That lists the image topic and a `camera_info` beside it. Bridge the image to a short name:

```bash
GZ_TOPIC=$(gz topic -l | grep -m1 '/flow_camera/image$')
ros2 run ros_gz_bridge parameter_bridge \
  "$GZ_TOPIC@sensor_msgs/msg/Image[gz.msgs.Image" \
  --ros-args -r "$GZ_TOPIC:=/camera/flow_image"
```

The `[` is a direction, Gazebo to ROS only, and the quotes keep bash from globbing it. After
that `/camera/flow_image` carries what the SDF declares: 100 by 100 pixels at 50 Hz.

`record_flight.sh` runs the lookup and the bridge itself on the flow airframe, so this section
is for working by hand.

## Things that caught me out

**`ros2 topic hz` reports nothing on `/fmu/out/*` topics.** In Humble it has no QoS flag, so
it stays on Reliable while PX4 publishes BestEffort. Nothing matches, and it sits at zero
samples with no error at all. `ros2 topic echo` does take `--qos-reliability best_effort`, so
use that and time the messages yourself.

**Arming is refused when headless.** With `NAV_DLL_ACT` above 0, PX4 wants a ground station
heartbeat before it will arm, and headless there isn't one. Setting it to 0 is fine for a hover
test, but it also switches off the datalink-loss failsafe, so it is not a flight default.

**Gazebo survives Ctrl-C.** `make px4_sitl gz_x500` starts the Gazebo server detached, so
stopping PX4 leaves it running. The next launch joins the stale world and fails preflight with
an attitude error. Clear it before relaunching:

```bash
pkill -9 -f '[g]z sim'
pkill -9 -f 'px4_sitl_default/bin/[p]x4'
rm -f /tmp/px4_lock-0 /tmp/px4-sock-0
```

The brackets stop `pkill` matching its own command line.

**`SIM_GPS_USED` sets the satellite count.** PX4 defaults it to 10 and the flow airframe sets it
to 0. Setting it to 1 gives a receiver with one satellite, which reports `fix_type: 0` forever
and fails preflight with `GPS fix too low`.

**Topics appear before the estimator has a position.** `/fmu/out/*` shows up in `ros2 topic
list` while EKF2 still reports `ekf2 missing data`, so a script that starts flying at that point
sends setpoints nobody acts on. `record_flight.sh` waits for `xy_valid` on
`vehicle_local_position_v1`.

---

Replayed from a clean shell on 28 July 2026: the workspace and topic checks above pass as
written. The apt and toolchain steps are the ones this machine was built from, checked against
what is actually installed rather than run a second time.
