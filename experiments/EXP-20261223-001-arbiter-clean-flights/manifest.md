# EXP-20261223-001-arbiter-clean-flights

| Field | Entry |
|-------|-------|
| Experiment id | EXP-20261223-001-arbiter-clean-flights |
| Date | 2026-12-23 |
| Goal | Whether the arbiter keeps every sensor trusted through a flight with no attack |
| Commit | ecea261 (seeds 1 to 3), 98f970c (seeds 21 to 23) |
| Seed(s) | 1, 2, 3, 21, 22, 23 |
| Mission | square |
| Model / world | gz_x500_flow / baylands |
| Attack | none |
| Attack onset | not applicable |
| Attack parameters | not applicable |
| Metrics | Trust level per sensor over the flight, longest time a sensor went without being cleared, and the gap between each sensor and the IMU reference |
| Repetitions | three seeds per set of limits |
| Data | `data/20261223_square_none_s{1,2,3,21,22,23}`, results.csv |

## Notes

At ecea261 the limits against the reference were 1.0 m/s in the flow monitor and 2.0 m/s in the
GNSS monitor and the arbiter. At 98f970c all of them are 2.5 m/s. The limit between GNSS and flow
is 2.0 m/s in both.

The new limit was chosen on the 20 clean flights of 7 August and checked on seven others, the
clean flights of 15 to 18 August and seeds 1 to 3 here. Seeds 21 to 23 were flown afterwards and
played no part in the choice.
