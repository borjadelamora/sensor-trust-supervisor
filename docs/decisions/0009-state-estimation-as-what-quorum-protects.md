# ADR-0009: State estimation as what Quorum protects

## Status
Accepted, 31/12/2026. Supersedes parts of [ADR-0007](0007-uncapped-accusations-and-the-all-untrusted-failsafe.md).

## Context
Until now Quorum has judged three sensors, GPS, optical flow and the camera. It has only compared velocities. But the drone flies by its state estimate, which is its position, velocity and attitude. GPS can report a false position with an honest velocity, and comparing velocities does not show it. The camera gives none of these values.

## Decision
Quorum protects the position and the velocity of the drone. Each of them is worked out in more than one way and the results are compared. North and east come first and altitude follows.

The sensors that can be judged as untrusted are GPS and optical flow with its laser. The camera is no longer one of them. It only shows whether flow can see the ground.

Attitude is taken from PX4 and trusted. The IMU, the barometer and the magnetometer are assumed not to be attacked, because the attacker is remote and cannot touch the drone.

## Consequences
Quorum will not notice a wrong attitude. PX4 corrects its attitude with GPS as well, so on a real drone a false GPS could bend it. In the simulation PX4 never receives the attacked GPS.

The arbiter will have to compare positions as well as velocities. The camera will lose its trust level.
