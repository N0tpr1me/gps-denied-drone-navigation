# Radio loss and low battery beside a wall

PX4's own failsafes outrank every flight mode, Structure Hold included: when the pilot's radio
goes or the battery reaches its critical level, PX4 leaves the mode, holds for a few seconds and
then returns home or lands. The safety manual says so (row F26, "as stock PX4") but nobody had
flown it 1 m off a wall. This page is that test in Gazebo.

## What is flown

`sim2real/px4/run_failsafe.py` starts the flights and scores them; `failsafe_flight.py` flies
one. Take off, settle, engage Structure Hold (or stay in PX4's Hold for the tuned PX4 side), and
20 s later one event. Nobody touches the controls after it.

- **Radio**: the sticks and the ground station's heartbeat stop together and stay away.
- **Battery**: the simulated battery runs down to 6 % (under PX4's critical level, 7 %), and
  24 s after PX4 reacts it goes on to empty (emergency level 5 %).

The score is on the true position from the event until the drone is down: how close it came to
the wall (a touch is under 0.40 m, as everywhere), how far it climbed and moved, the distance
to the deck where there is one, and each PX4 mode with its time.

**The failsafe settings are PX4's defaults for a real drone, not its simulator's.** PX4's
simulator start-up changes two of them (it returns home on a lost ground station, and allows
1 s without sticks), so the runner sets them back. One is not the default: `COM_LOW_BAT_ACT`
is 0 on a new PX4 (only a warning) and is flown at 3, return at critical and land at
emergency, the usual choice.

| Parameter | Flown | Meaning |
|---|---|---|
| `NAV_RCL_ACT` | 2 | Radio lost: return home |
| `COM_RC_LOSS_T` | 0.5 s | Sticks silent this long is a lost radio |
| `NAV_DLL_ACT` | 0 | Ground station lost, on its own: nothing |
| `COM_FAIL_ACT_T` | 5 s | PX4 holds this long before it acts |
| `COM_LOW_BAT_ACT` | 3 | Return at critical, land at emergency |

```
python -m sim2real.px4.run_failsafe --label radio --event radio \
    --params eval/baselines/px4_tuned_v2.params --seeds 1 2 3 4 5 6 7 8
python -m sim2real.px4.run_failsafe --label battery --event battery \
    --params eval/baselines/px4_tuned_v2.params --seeds 1 2 3 4 5 6 7 8
python -m sim2real.px4.run_failsafe --label radio_gps_deck --event radio --gps \
    --home-back-m 12 --scenario deck_open_8ms_flow \
    --params eval/baselines/px4_tuned_v2.params --seeds 1 2 3 4
```

## What happened (2026-12-24, cloud, v24 in the module)

64 scored flights in a Claude cloud container (Linux, 4 CPUs, Docker, two flights at a time)
on the SITL image built from `98717ee` (PX4 v1.17.0), `eval/baselines/px4_tuned_v2.params`,
wind and estimate as in the benchmark. Mean real-time factor about 1.0; single 5 s samples
dipped lower, most often while a drone was grinding against a deck.
Two more were void: PX4's battery simulator had stopped before take-off, nothing ran down, and
the seeds were flown again.

| Event | Where home was | Overhead | PX4's action | Controller | Flights | Hit what was overhead | Touched the wall | Down and disarmed |
|---|---|---|---|---|---|---|---|---|
| Radio | Right under the drone | Slab at 5 m | Return | Structure Hold v24 | 8 | 0 | 0 (closest 0.93 m) | 8, in 9 to 10 s |
| Radio | Right under the drone | Slab at 5 m | Return | Tuned PX4 | 8 | 0 | 0 (0.92 m) | 8, in 9 to 10 s |
| Battery | Right under the drone | Slab at 5 m | Return | Structure Hold v24 | 8 | 0 | 0 (0.87 m) | 8, 9 s after PX4 reacted |
| Battery | Right under the drone | Slab at 5 m | Return | Tuned PX4 | 8 | 0 | 0 (0.52 m) | 8, 9 s after PX4 reacted |
| Radio, no GPS | 12 m behind | Bridge deck at 4 m | Return | Structure Hold v24 | 4 | **4** | not near it | 0 in 2 minutes |
| Radio, no GPS | 12 m behind | Bridge deck at 4 m | Return | Tuned PX4 | 4 | **4** | not near it | 0 in 2 minutes |
| Radio, GPS on | 12 m behind | Bridge deck at 4 m | Return | Structure Hold v24 | 4 | **4** | not near it | 0 in 2 minutes |
| Radio, GPS on | 12 m behind | Bridge deck at 4 m | Return | Tuned PX4 | 4 | **4** | not near it | 0 in 2 minutes |
| Radio, GPS on | 12 m behind | Bridge deck at 4 m | **Land** | Structure Hold v24 | 4 | 0 | not near it | 4, in 9 s |
| Radio, GPS on | 12 m behind | Bridge deck at 4 m | **Land** | Tuned PX4 | 4 | 0 | not near it | 4, in 9 s |
| Radio, GPS on | 12 m behind | Slab at 5 m, 1 m from a wall | Return | Structure Hold v24 | 4 | **4** | **4** | 0 (one on the ground at the end) |
| Radio, GPS on | 12 m behind | Slab at 5 m, 1 m from a wall | Return | Tuned PX4 | 4 | **4** | **4** | 0 |

In plain words:

- **Return is dangerous under anything.** On all 24 flights where home was 12 m away, PX4
  climbed first and hit the deck or the slab. Mostly it stayed pressed against it with the
  motors running; beside the wall it was thrown about and hit the wall too, and some drones
  fell to the ground and climbed again.
- **It has nothing to do with Structure Hold or with GPS.** PX4 leaves the module's mode, so
  tuned PX4 on its own does the same. Without GPS it does it too: PX4 needs only a home
  position, and it has one as soon as the VIO companion tells it where its origin is.
- **What decides it is the distance from home.** Within about 2 m of home (`NAV_ACC_RAD`) PX4
  does not climb and lands where it is. From 2 to 10 m it climbs to as high as home is far,
  and at least about 4 m. Beyond 10 m (`RTL_MIN_DIST`) it climbs to 30 m (`RTL_RETURN_ALT`).
  The 2 to 10 m part is read from PX4's source, not flown.
- **Land fixes it.** With `NAV_RCL_ACT` 3 all 8 flights came straight down in 9 s and moved
  0.2 m at most. For the battery the same choice is `COM_LOW_BAT_ACT` 2 (land at critical);
  that setting was not flown, but it is the same Land mode.
- While PX4 waited its 5 s in Hold and landed, nobody touched the wall from 1 m away. Tuned
  PX4 came as close as 0.52 m.

**What to set on a drone that works near structures:** `NAV_RCL_ACT` 3, `COM_LOW_BAT_ACT` 2, and
`GF_ACTION` 5 if a geofence is used. The integration guide and the partner pack say so now. The
module does not change these: they are the drone maker's failsafes, and they win over every mode.

Not flown: a lost ground station on its own (`NAV_DLL_ACT`), the emergency battery level (every
flight was down before it), a radio that comes back, and Land over water or an uneven floor.
The safety manual's row F26 still says "as stock PX4"; a line about Return under a structure is
proposed for its next version, which needs a new signature.
