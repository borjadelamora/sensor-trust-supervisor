# Architecture

What the system looks like so far. This is a sketch: the offboard flight node, the attack
injector, the three monitors and the arbiter exist, while the behaviour tree above them is still
a plan. It grows as things get built.

## Tiers

```
  Gazebo            x500_flow quadcopter, simulated sensors with noise:
     |              GPS, IMU, barometer, magnetometer, downward camera, lidar
     v
  PX4 SITL          EKF2 estimator, flight modes, offboard control
     |
     |              uORB topics bridged to ROS 2 by the Micro XRCE-DDS agent,
     |              camera frames by a second bridge out of Gazebo
     v
  ROS 2 Humble      quorum_offboard: reads a mission file and flies it
     |              quorum_injector: relays the sensor topics, corrupting them on demand
     v
  /quorum/*         what the supervision layer reads
     |
     v
  quorum_monitors   gnss_monitor: a physics gate on the fix and a velocity residual
     |              flow_monitor: a velocity residual on the flow
     |              camera_monitor: the frame mean against a band
     |              each publishing a trust report
     v
  quorum_arbiter    arbiter_node: one trust level per sensor
     |
     v
  (to come)         behaviour tree
```

The layering is the point of the project. PX4's estimator stays exactly as it is, and whatever
Quorum adds sits above it rather than inside it.

## Topics

What the offboard node uses, with the rates measured on this machine:

| Topic | Rate | Carries |
|---|---|---|
| `/fmu/out/vehicle_local_position_v1` | 50 Hz | EKF position and velocity in NED, with validity flags |
| `/fmu/out/vehicle_status_v1` | 2 Hz | arming state and current flight mode |
| `/fmu/out/vehicle_attitude` | 50 Hz | orientation quaternion |
| `/fmu/out/vehicle_gps_position` | 30 Hz | GPS fix |
| `/fmu/out/sensor_combined` | 100 Hz | IMU: accelerometer and gyroscope |
| `/fmu/in/offboard_control_mode` | 10 Hz | which setpoint fields PX4 should honour |
| `/fmu/in/trajectory_setpoint` | 10 Hz | the position setpoint being commanded |
| `/fmu/in/vehicle_command` | on demand | arm, and switch to offboard mode |

GPS at 30 Hz is the slowest of the three sensors that matter later, so a cross-check between
GPS and another sensor runs at GPS's rate rather than the faster one's.

The `x500_flow` airframe adds three more, recorded since the flow assessment:

| Topic | Rate | Carries |
|---|---|---|
| `/fmu/out/vehicle_optical_flow_vel` | 45 Hz | flow velocity in m/s, gyro-compensated and scaled by range |
| `/fmu/out/sensor_optical_flow` | 45 Hz | raw flow in rad, with a quality byte |
| `/fmu/out/distance_sensor` | 41 Hz | downward lidar range |

None of those three reach ROS 2 without editing PX4's bridge topic list, and flow only works
over textured ground. Both are covered in [tools/SETUP.md](../tools/SETUP.md) and
[ADR-0003](decisions/0003-textured-world-for-optical-flow.md).

The camera is a Gazebo sensor and reaches ROS 2 through a bridge of its own, `ros_gz_bridge`
alongside the XRCE-DDS agent:

| Topic | Rate | Carries |
|---|---|---|
| `/camera/flow_image` | 45 Hz | 100×100 `rgb8` frames, straight out of Gazebo |

## The relay

Everything the supervision layer reads arrives on a `/quorum/*` twin. `quorum_injector`
subscribes to each source, applies whatever the scenario file asks of it, and republishes under
the new name. Given no scenario it republishes untouched.

| Source | Twin |
|---|---|
| `/fmu/out/vehicle_gps_position` | `/quorum/vehicle_gps_position` |
| `/fmu/out/sensor_combined` | `/quorum/sensor_combined` |
| `/fmu/out/sensor_optical_flow` | `/quorum/sensor_optical_flow` |
| `/fmu/out/vehicle_optical_flow_vel` | `/quorum/vehicle_optical_flow_vel` |
| `/fmu/out/vehicle_attitude` | `/quorum/vehicle_attitude` |
| `/fmu/out/distance_sensor` | `/quorum/distance_sensor` |
| `/fmu/out/vehicle_air_data` | `/quorum/vehicle_air_data` |
| `/camera/flow_image` | `/quorum/flow_image` |

PX4 navigates on the sources, and the twins exist for the supervision layer alone. That keeps
the autopilot as it ships and every run reproducible from a seed, and it makes the reach of an
attack precise: it changes what the supervision layer believes, and arrives at the vehicle
through whatever navigates on the twins. Currently the mission flies from the sources, so an
attacked flight follows the same square as a clean one.

The IMU is the reference the other two channels get checked against, so `sensor_combined` is
relayed as it comes and v1 trusts it. `vehicle_attitude` is relayed on the same terms: the
accelerations are in the body frame, and the quaternion is what turns them into NED. It comes
out of EKF2 rather than off a sensor, so it is not as independent of GPS as the raw IMU is.

Attack onsets are counted in PX4's clock, from the first stamp the relay sees, so all three
channels are timed against one reference.

## The monitors

GNSS compares fix velocity against a velocity dead reckoned from the IMU, and bounds the speed
two consecutive fixes imply against what the airframe can fly. Flow compares its velocity against
a reference dead reckoned the same way, anchored on flow.

The camera takes the mean of every byte in a frame and measures how far it sits from the centre
of a band drawn from benign flights. That makes it a plausibility check, and it catches a lens
that has gone dark or saturated. A held frame keeps its mean, so `CameraFreeze` reads as healthy.

All three hold a `Debounce`, which raises a level once the residual has disagreed with the level
held for a whole sustain period. One agreeing sample clears the count.

`SensorMonitor` is the reporting contract: name the sensor, report the level, report the last
judgement, reset. Each monitor keeps its own typed entry point for judging a sample, since a fix,
a flow reading and a frame are different types with different failure modes. The two
dead-reckoning feeds moved onto the velocity monitors themselves when the camera arrived.

| Topic | Rate | Carries |
|---|---|---|
| `/quorum/gnss_residual` | 30 Hz | GPS velocity minus dead reckoning, in NED |
| `/quorum/flow_residual` | 45 Hz | flow's horizontal disagreement, in m/s |
| `/quorum/camera_residual` | 45 Hz | the frame mean, in pixel levels |
| `/quorum/trust/gnss` | 30 Hz | `TrustReport`: sensor, level, residual, stamp |
| `/quorum/trust/flow` | 45 Hz | the same, for flow |
| `/quorum/trust/camera` | 45 Hz | the same, for the camera |

The camera's stamp is Gazebo sim time where the other two are PX4 microseconds, so the arbiter
judges camera staleness on arrival.

A monitor publishes a level and the residual behind it. It cannot ban a sensor, since only the
arbiter does that.

Two limits are measured. The residual carries only what changed since its anchor, and the anchor
is retaken when it ages out, so a settled bias goes invisible
([EXP-20260815-001](../experiments/EXP-20260815-001-gnss-velocity-residual/FINDINGS.md)). And a
level says the sensor and the reference disagree without saying which moved, so a monitor can
raise one while its own sensor is clean
([EXP-20260817-001](../experiments/EXP-20260817-001-interface-refly/FINDINGS.md)).

The camera's band is a third. It comes from four benign flights on one seed, 10 168 frames
spanning 77.79 to 133.21 and the battery is what will show whether other terrain sits inside it
([EXP-20260818-001](../experiments/EXP-20260818-001-camera-monitor/FINDINGS.md)).

## The arbiter

The arbiter turns the three reports into one trust level per sensor. It runs on every IMU sample
and compares GNSS and flow with each other and with a reference it dead reckons from the IMU.

| Pair that disagrees | Limit | Accused |
|---|---|---|
| GNSS and the reference | 2.5 m/s | GNSS |
| flow and the reference | 2.5 m/s | flow |
| only GNSS and flow | 2.0 m/s | both, since nothing shows which one is wrong |

A sensor is also accused when its own monitor reports it suspect or its data is more than 0.1 s
old. The camera has no velocity to compare, so it depends on its monitor alone.

After 2 s accused a sensor is Suspect, and after 3 s more it is Banned for the rest of the flight.
A Suspect sensor is Trusted again after 3 s without an accusation.

| Topic | Rate | Carries |
|---|---|---|
| `/quorum/trust_state` | one per IMU sample | `TrustState`: level and evidence per sensor, and the vote behind them |

The anchor, the clock and the attacks this still misses are in
[ADR-0008](decisions/0008-arbiter-reference-and-clock.md).

## Frames

PX4 works in NED and ROS conventionally works in ENU. The mission files and the node both speak
NED, so there is one boundary rather than conversions scattered through the code. If ENU ever
enters, it converts in one named function and nowhere else.
