# ADR-0010: GPS as the start of dead reckoning

## Status
Accepted, 31/12/2026. Supersedes parts of [ADR-0008](0008-arbiter-reference-and-clock.md).

## Context
For state estimation, Quorum considers several estimates of the same value. Position north and east and velocity have different ways of being estimated.

As of now, dead reckoning anchors on other sensor readings. This means, while drift is corrected through re-anchoring, the reference for velocity is directly influenced by other sensors.

## Decision
For now, the dead-reckoned estimates for velocity and position will only be anchored by GPS and flow on initialisation. Quorum assumes a safe initialisation, in which the readings of both are true.

Making each way of estimating a value independent from the others in terms of sensors used could make accusations more accurate, as undetected attacks are propagated less.

Whether some sort of anchoring upon low uncertainty, determined by the arbiter and the behaviour tree, could be implemented is to be investigated.

## Consequences
The position from flow drifts more the further the drone flies, and the velocity from the IMU the longer it flies. If flow stops for too long, that position is lost for the rest of the flight.

Until the behaviour tree exists, the velocity from the IMU still starts again after 10 s.
