# ADR-0010: GPS as the start of dead reckoning

## Status
Accepted, 31/12/2026.

## Context
For state estimation, Quorum considers several estimates of the same value. Position north and east has two, GPS and optical flow. Velocity north and east has three, GPS, optical flow and the IMU.

Two of these are dead reckoned, the position from flow and the velocity from the IMU. They need a start value and they drift. GPS could correct the drift. But if GPS is under an attack that has not been detected, the correction also puts the attack into the estimate that should reveal it.

## Decision
For now, both take their start from GPS. The position from flow does it once and is never corrected. The velocity from the IMU starts from the mean of GPS and flow and does it again after 10 s, as in [ADR-0008](0008-arbiter-reference-and-clock.md).

I assume a safe initialisation, so GPS is honest at the first start.

Whether GPS should also correct the drift is an open question that I will investigate.

## Consequences
The position from flow drifts more the further the drone flies. If flow stops for too long, that position is lost for the rest of the flight.

The velocity from the IMU drifts for 10 s at most, but an undetected attack can enter each time it starts again.
