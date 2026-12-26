# Ten-minute holds

Every benchmark hold is 60 s. An inspector holds one bay for 5 to 10 minutes. This test asks
whether Structure Hold and tuned PX4 stay where they were over that time, or creep.

**What is flown.** `sim2real/gazebo/scenarios/wall1m_long_4ms.yaml`: 1 m off a wall, 4 m/s mean
wind with 20 gusts, a 600 s hold, in Gazebo on the scripted camera estimate.

**The estimate walks for the whole hold.** The benchmark profiles stop the slow walk of the
position estimate at 0.3 m, which is right for 60 s and would hide the creep here.
`vio_long_at_engage` and `vio_long_at_hover` are the benchmark profiles with that stop moved to
5 m and nothing else changed. The walk is 0.01 m per square root of a second per axis, so after
ten minutes it is about 0.25 m (one standard deviation per axis).

**No controller can take the walk back.** Both fly on the estimate, so when it walks they walk
with it. What a controller decides is the wobble around that, and what the module adds is the
forward rangefinder, which sees the wall directly. So `eval/long_hold.py` splits each minute
into the p95 against the fixed hold point, the wobble around that minute's own average, and how
far the drone sat off on average toward the wall, along it and in height.

```
python -m eval.baselines.run_baseline --runner hold --label v24_long --jobs 1 --seeds 1 2 3 4 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_long_4ms \
    -- --profile vio_long_at_engage --rangefinder --hold-s 600
python -m eval.baselines.run_baseline --label tuned_long --jobs 1 --seeds 1 2 3 4 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_long_4ms \
    -- --profile vio_long_at_hover
python -m eval.long_hold runs/<tuned batch>/batch.json runs/<module batch>/batch.json
```

## Result: eight 10-minute flights each

**This section is v24 as it was before the wall guard gave the hold point back.** That was fixed the
same day: it then held 0.47 m over ten minutes, not 0.67, and with the module of 2026-12-25 0.38 m
("The guard gives the point back" and the last section, below).

Flown 2026-12-24 in the cloud (`experiments/LOG.md`), scored on the true position against the
fixed hold point. v24 flew with its forward rangefinder; tuned PX4 is `px4_tuned_v2.params`.

| Over the whole hold, 8 seeds | Tuned PX4 | v24 |
| --- | --- | --- |
| p95 error, mean (worst seed) | **0.52 m** (0.63) | 0.67 m (0.96) |
| Furthest toward the wall, mean (worst seed) | 0.52 m (0.68) | **0.06 m** (0.10) |
| Closest to the wall, of the 1 m asked for | 0.32 m | **0.90 m** |
| Wall contacts, crashes | 0, 0 | 0, 0 |

Minute by minute, mean of the 8 flights (sat off: minus is away from the wall):

| Minute | p95, tuned / v24 m | Wobble p95, tuned / v24 m | Sat off toward the wall, tuned / v24 m | Off along the wall, tuned / v24 m | Closest to the wall, tuned / v24 m |
| --- | --- | --- | --- | --- | --- |
| 1 | 0.32 / 0.19 | 0.26 / 0.12 | 0.01 / 0.00 | 0.07 / 0.05 | 0.52 / 0.90 |
| 2 | 0.48 / 0.30 | 0.32 / 0.17 | -0.02 / -0.06 | 0.11 / 0.08 | 0.39 / 0.92 |
| 3 | 0.49 / 0.36 | 0.32 / 0.13 | 0.00 / -0.16 | 0.12 / 0.08 | 0.41 / 0.95 |
| 4 | 0.38 / 0.48 | 0.23 / 0.12 | -0.01 / -0.27 | 0.15 / 0.15 | 0.45 / 0.96 |
| 5 | 0.51 / 0.51 | 0.34 / 0.09 | -0.06 / -0.34 | 0.14 / 0.14 | 0.42 / 0.97 |
| 6 | 0.45 / 0.59 | 0.26 / 0.10 | -0.05 / -0.45 | 0.13 / 0.12 | 0.36 / 0.99 |
| 7 | 0.55 / 0.61 | 0.35 / 0.12 | -0.10 / -0.47 | 0.19 / 0.16 | 0.43 / 0.99 |
| 8 | 0.45 / 0.60 | 0.24 / 0.13 | -0.12 / -0.48 | 0.16 / 0.18 | 0.46 / 1.04 |
| 9 | 0.54 / 0.64 | 0.32 / 0.11 | -0.13 / -0.49 | 0.19 / 0.19 | 0.62 / 1.07 |
| 10 | 0.59 / 0.67 | 0.34 / 0.10 | -0.12 / -0.53 | 0.20 / 0.21 | 0.32 / 1.08 |

- **Over ten minutes v24 is the looser of the two, by 29 %.** In the first minute it is the
  tighter one, as in the 60 s benchmark (0.19 against 0.32 m); from the fourth minute it is not.
- **It is steadier and safer all the way through.** It wobbles about a third as much, and it was
  never closer to the wall than 0.90 m, while tuned PX4 came to 0.32 m.
- **The loss is one thing: v24 ends up half a metre further out than it was asked to be.** That
  is the wall guard, next section.
- Along the wall both creep the same 0.2 m by the end: that is the estimate walking, and neither
  can see it.
- The 60 s benchmark must not be quoted as if it held for a whole inspection.
- One tuned PX4 flight (seed 1) is scored over 566 s, not 600: the scored window ends when the
  true height leaves 0.3 m either side of the hover height for good, and its height sank by that
  much. That leaves its worst stretch out, in tuned PX4's favour.

## The wall guard never gives the hold point back

What a 60 s test cannot show: over ten minutes the wall guard moves the drone away from the
wall and leaves it there. It did so in all 8 v24 flights: by the end the hold point had moved
back by 0.06 to 0.82 m (0.17, 0.76, 0.06, 0.66, 0.53, 0.82, 0.65 and 0.48 m on seeds 1 to 8).

One of them, second by second (seed 2; distance to the wall in metres):

| Time in the flight | True distance | Distance the estimate says | Where the hold point is | Moved back so far |
| --- | --- | --- | --- | --- |
| 194 s | 1.00 | 0.85 | 0.98 | 0 |
| 196 s, the estimate jumps 1.2 m away from the wall | 1.01 | 2.09 | 1.75 | 0.76 |
| 202 s | 1.79 | 2.10 | 1.75 | 0.76 |
| 208 s, the jump has faded | 1.74 | 1.74 | 1.75 | 0.76 |
| 316 s | 1.75 | 1.56 | 1.75 | 0.76 |

- **The first move does what the guard is for.** While the estimate is 1.2 m wrong, a controller
  that trusts it and flies to the old hold point heads into the wall. The guard measures the wall
  and moves the point back so that at least 0.7 m is left (`SH_WALL_MIN`). It does not know that
  v24 reads the rangefinder itself (next section).
- **Staying there is the cost.** The jump fades within 10 to 15 s and the old point is safe
  again, but the guard only ever moves the point away from the wall (`WallGuard.hpp`, Decided:
  a long or missing range reading must never walk the drone toward the wall). So every jump
  leaves the drone a little further out, and the camera loses its distance.
- It is on the safe side: nothing came near the wall because of it.

## The same flights with the guard off

Seeds 1 to 4 again with `SH_WALL_MIN` 0, nothing else changed:

| Seeds 1 to 4, p95 over the whole 10 minutes | Mean m | Per seed m | Closest to the wall m |
| --- | --- | --- | --- |
| Tuned PX4 | 0.53 | 0.63, 0.48, 0.40, 0.61 | 0.41 |
| v24, guard on (as released) | 0.62 | 0.49, 0.86, 0.32, 0.83 | 0.90 |
| v24, guard off | **0.37** | 0.44, 0.31, 0.31, 0.43 | 0.90 |

- **The guard's steps are what makes v24 the looser one.** Without them it is 30 % tighter than
  tuned PX4 on the same seeds, and it sits within 0.03 m of the distance it was asked for after
  ten minutes instead of half a metre out. What is left is the creep along the wall and in height.
- **v24 did not need the steps on these flights.** Through the same 1.2 m jump (seed 2, 196 s) it
  stayed between 0.97 and 1.01 m from the wall with the guard off, because it holds its distance
  on the rangefinder. It came no closer than with the guard on.
- **That is not a reason to fly without the guard.** It is 4 flights with one kind of fault. The
  guard is there for the cases this did not fly: a policy that gets it wrong, v22 (which has no
  rangefinder input), a trip that hands over to Structure Hover. Leave `SH_WALL_MIN` at its default.

## The guard gives the point back

Built and flown 2026-12-24 (Decided, Zain; `SH_WALL_BACK`, `docs/decisions.md`): once the
rangefinder has shown for 5 s without a break that there is room, the hold point goes back at
0.1 m/s to where it was at the engage, never past it and never closer than `SH_WALL_MIN` + 0.1 m.
Only Structure Hold does this. `SH_WALL_BACK` 0 is the old behaviour. The table in "Result" above is
v24 before this change; the same 8 seeds again with it:

| Over the whole hold, 8 seeds | Tuned PX4 | v24 before | v24 with the point given back |
| --- | --- | --- | --- |
| p95 error, mean (worst seed) | 0.52 m (0.63) | 0.67 m (0.96) | **0.47 m** (0.65) |
| p95 of the distance to the wall alone, off the 1 m asked for, mean (worst) | 0.33 m (0.44) | 0.53 m (0.86) | **0.17 m** (0.40) |
| Closest to the wall | 0.32 m | 0.90 m | 0.90 m |
| Hold point still moved back at the end of the hold | does not apply | 8 of 8, 0.06 to 0.82 m | 1 of 8, 0.24 m, a step the guard had just made |
| Wall contacts | 0 | 0 | 0 |

| p95 per seed, m | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| v24 before | 0.49 | 0.86 | 0.32 | 0.83 | 0.58 | 0.96 | 0.71 | 0.58 |
| v24 with the point given back | 0.44 | 0.65 | 0.31 | 0.47 | 0.42 | 0.56 | 0.41 | 0.46 |

- **Every seed is tighter, by 3 to 43 %, 30 % on average.** The drone now sits within
  0.06 m of the distance it was asked for in every minute, on average, where it used to end half a
  metre out.
- **Over ten minutes v24 is now 10 % tighter than tuned PX4, not 29 % looser.** That is a small
  lead for 8 flights. The distance to the wall is where the difference is: half of tuned PX4's error.
- **It does not undo every step.** The point comes back only while the beam is on the surface the
  step was measured on. When a short return off dust caused the step, clear air is another surface
  to the module, and the point stays where the guard put it, as it always did (one of 8 dust flights,
  0.46 m, the same day). An object that moved in front of the drone may still be next to it, so this
  stays on the safe side; engaging again starts a new hold point.
- **What is left is mostly height and the creep along the wall**, which both controllers have:
  the barometer drifts by up to half a metre over ten minutes, by a different amount each flight,
  and the estimate walks. The guard has no part in either.
- **It wobbles more than before** (about 0.2 m p95 within a minute, against 0.12 m), because the
  drone now goes out on a jump and comes back.
- The guard still steps back on every jump, as it should. With the guard off v24 was tighter still
  on seeds 1 to 4 (0.37 against 0.47 m), for the reasons above that is not a setting to fly.
- The scorer flags seeds 2 and 6 as crashed. Neither was: no contact, both landed normally. The
  hold is timed on the wall clock, the simulator lost about 2 s while those two flew side by side,
  and 595.6 s of flight is under the scorer's 597 s for a full hold.

**The other flights did not change.** The same day, same module: the 60 s benchmark holds 0.181, 0.180
and 0.186 m at calm, 4 and 8 m/s (8 seeds each, 0 crashes, closest 0.89 m; v24's release flights 0.179,
0.181 and 0.185 m, tuned PX4 0.33 m), the nine field faults touched nothing in 72 flights
(`docs/fault-rates.md`), and a glass wall holds 0.18 m as before (`docs/wall-range.md`).

## Again on the module of 2026-12-25

The second group of simulations changed the module (`docs/combined-faults.md`, "What the fixes cost
on a healthy flight"): the rangefinder's target no longer moves back with the wall guard. The same eight
flights again, four at a time, no flight over 2 % IMU loss:

| Over the whole hold, 8 seeds | Tuned PX4 | v24, module of 2026-12-24 | v24, module of 2026-12-25 |
| --- | --- | --- | --- |
| p95 error, mean (worst seed) | 0.52 m (0.63) | 0.47 m (0.65) | **0.38 m** (0.52) |
| p95 of the distance to the wall alone, mean (worst) | 0.33 m (0.44) | 0.17 m (0.40) | **0.04 m** (0.05) |
| Closest to the wall | 0.32 m | 0.90 m | 0.89 m |

| p95 per seed, m | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| v24, module of 2026-12-25 | 0.46 | 0.25 | 0.31 | 0.41 | 0.37 | 0.52 | 0.32 | 0.42 |

- **v24 is now 26 % tighter than tuned PX4 over ten minutes.** It keeps its distance to the wall to
  within 5 cm on every seed, all the way through the camera's jumps. The guard still steps the
  hold point back on a jump, but the rangefinder's target stays where the drone engaged, and v24
  follows that. This is what the flights with the guard off had shown (0.37 m on seeds 1 to 4,
  0.36 m now, with the guard on).
- **All that is left is height and the creep along the wall**, about 0.2 m each by the end, which nothing
  on board measures.
- No flight is flagged as crashed any more: a hold the module was still flying when the runner ended
  it now counts as a full one, even when the machine's clock made it a few seconds short.
