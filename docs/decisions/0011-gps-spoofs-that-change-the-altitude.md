# ADR-0011: GPS spoofs that change the altitude

## Status
Accepted, 01/01/2027. Supersedes parts of [ADR-0005](0005-attack-profiles-and-episodes.md).

## Context
In ADR-0005 the GPS spoof left the altitude alone because there was no barometer to compare it with. Since [ADR-0009](0009-state-estimation-as-what-quorum-protects.md) the altitude is part of what Quorum protects.

## Decision
The GPS spoof can change the altitude as well. The vertical offset follows the same profile as the horizontal one, so the false altitude and the false down speed agree.

The existing GPS spoofs keep the altitude true, with a vertical offset of 0.

## Consequences
A GPS spoof can now move the drone's position in all three directions, or its altitude alone.
