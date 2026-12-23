# ADR-0008: The arbiter's reference and its clock

## Status
Accepted, 23/12/2026.

## Context
When GPS and flow disagree, the arbiter relies on a third velocity to determine which one is wrong. I dead reckon it from the IMU, since v1 does not attack that. It drifts, so it has to be anchored on the same two sensors it is used to check.

Timing was the other problem. px4 stamps jump forward, by up to 6.13 s in EXP-20260812-004, which could ban a sensor in a single cycle. On a wall clock, the gaps of up to 3.0 s between messages on clean flights would count as silence.

## Decision
The reference is anchored on the mean of GPS and flow when both are trusted and agree, but only if it has no valid value. That is at the start, after 10 s or after an IMU gap or attitude reset.

I first planned to re-anchor every time the two agreed. I compared both on 27 clean flights with a drift added to one sensor. Keeping the anchor banned only that sensor in 147 of 270 replays, against 116 for re-anchoring. With the same drift on both and re-anchoring every time, the vote alone never detected it.

Time is counted from the IMU stamps with each step capped at 0.05 s, so a jump only counts as one short interval. A stale input counts as an accusation, and a banned sensor is left out of the comparisons.

## Consequences
A slow shared drift is still missed, because after 10 s the reference is anchored on it. So is ATK-002, since its 1.0 m/s is no larger than the disagreement on clean flights.

The wrong sensor can also be banned. With no valid reference both are accused, and once one is banned the other has nothing to be compared against. This happened in 2 of the 270 replays, and both were banned in 68.

The IMU is not checked, so a fault in it would show up as accusations against GPS and flow.
