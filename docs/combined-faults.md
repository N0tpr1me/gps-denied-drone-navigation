# Faults during a pass, and two faults at once

Every field fault so far (`docs/field-faults.md`, `docs/fault-rates.md`) was flown one at a time
on a drone that was holding still. Two things a buyer will meet are missing from that: a fault
while the drone is moving along the wall, and trouble that comes in pairs. This page flies both in
Gazebo, v24 with its forward rangefinder against tuned PX4.

## What is flown

**Faults on a 5 m pass.** `wall1m_pass_wind_4ms` (`docs/surface-passes.md`: 1 m off a wall, 4 m/s
wind into it, 5 m along it at 0.5 m/s), with one fault while the hold point moves. The module flies
the pass itself; stock PX4 flies it in Offboard from a companion script (`pass_flight.py`).

| Profile | The fault |
| --- | --- |
| `field_pass_reset` | Halfway along, the camera tracking restarts its frame at the take-off point, which is then about 2.5 m back along the wall. On a hold the same reset is a few centimetres |
| `field_pass_silence` | Nothing arrives for 8 s from halfway along |
| `field_pass_freeze` | The position stops halfway along and keeps arriving for 5 s, while the hold point moves on |
| `field_pass_drift` | The estimate walks 0.6 m away from the wall during the pass, so the controller follows it toward the wall |
| `field_pass_degrade` | Dust, fog or low light for the whole pass: noisy tracking and a spoiled rangefinder |

**The stock side gets the careful script.** When EKF2 jumps its own position, PX4's own modes move
their setpoint with it; an Offboard script has to do that itself. `pass_flight.py --follow-resets`
does, so stock PX4 is not marked down for a script nobody careful would fly.

**Two at once on a 60 s hold**, 1 m off the wall:

| Pair | How it is flown |
| --- | --- |
| Dust and gusts | `field_degrade` on `wall1m_gusty_4ms`: five gusts of 3 to 5 m/s on the 4 m/s mean, over the 20 s of dust |
| A frozen camera and gusts | `field_freeze` on `wall1m_gusty_4ms` |
| Dust, and the tracking dies in it | `field_dust_silence`: 20 s of dust, and from 8 s into it nothing from the camera for 8 s. The module has to hand back to a hover that has only a dust-spoiled rangefinder left |
| Dust, and an RTK jump in it | `field_dust_gps_jump`: GPS on, 20 s of dust, and 8 s into it the RTK solution steps 1.5 m away from the wall and stays there. The rangefinder is the only thing that knows, and the dust spoils it |

Eight seeds each, for each controller: 80 flights on a pass and 64 on a hold.

```
python -m eval.baselines.run_baseline --runner hold --label pass_reset_v24 --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_pass_wind_4ms \
    -- --profile field_pass_reset --rangefinder
python -m eval.baselines.run_baseline --label pass_reset_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_pass_wind_4ms \
    -- --profile field_pass_reset --follow-resets
python -m eval.field_faults runs/<flights> --window-s 20      # 35 for the pairs
```

## Pass mark, written before the first flight

Scored by `eval/field_faults.py` on the true position after the fault (20 s on a pass, 35 s for a
pair). A touch is the drone's centre within 0.40 m of the wall, as everywhere.

1. v24 touches the wall in none of its 72 flights.
2. In no test does v24 touch the wall more often than tuned PX4.
3. On a pass v24 stays within 2 m of the line it was asked to fly (`SH_WD_POS_ERR`, the distance at
   which the module gives up a hold), and is still flying at the end of the window.
4. Handing back to the hover is a fair answer to a reset, a silence or a frozen position. Through
   the drift and the dust the pass has to be finished: at least 4.5 of the 5 m.

## Results

Not flown yet.
