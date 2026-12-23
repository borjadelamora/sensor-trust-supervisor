# EXP-20261223-001-arbiter-clean-flights—findings

At its first limits the arbiter banned a healthy sensor on all three clean flights. With the limits
against the IMU reference raised to 2.5 m/s, three new flights stayed trusted throughout.

## Result

| Seed | Commit | GNSS | Flow | Largest gap, GNSS to reference |
|---|---|---|---|---|
| 1 | ecea261 | banned at 21.4 s | banned at 18.9 s | 2.42 m/s |
| 2 | ecea261 | trusted | banned at 27.5 s | 1.78 m/s |
| 3 | ecea261 | trusted | banned at 67.6 s | 1.25 m/s |
| 21 | 98f970c | trusted | trusted | 1.90 m/s |
| 22 | 98f970c | trusted | trusted | 1.89 m/s |
| 23 | 98f970c | trusted | trusted | 1.93 m/s |

GNSS and flow agreed within 0.94 m/s for 95% of every flight, so the error was in the reference.
The flow monitor's limit of 1.0 m/s was below that drift and it went suspect first each time.

## Choosing the limit

I replayed 27 recorded clean flights. The first limits raise a false alarm on 14 of them, 2.5 m/s
on one without a ban, and 3.0 m/s on none. At 3.0 m/s one ATK-004 recording is no longer caught,
so I chose 2.5 m/s.

## What I would change next time

I set the first limits from a single seed, which was not enough to show how much the drift varies.
The new limit is only 0.08 m/s above the largest GNSS gap on seed 1, so a false alarm is possible.
The better fix is to reduce the drift itself.
