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
