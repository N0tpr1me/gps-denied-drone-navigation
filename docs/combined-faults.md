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

@@TABLE@@

### What the first flights found: five mistakes

When the position estimate is gone and a wall is ahead, the module hands back to Structure Hover,
which keeps the distance to the wall on the rangefinder alone (`SH_HB_RANGE`). Nothing measures
the drone's place along the wall then. These tests showed it doing worse than it needs to.

**It did not stop.** On `field_pass_freeze` the camera's position freezes while the drone flies
along the wall at 0.5 m/s. The hand-back came a second later, as it should, and the distance to the
wall was kept (closest 0.96 m), but along the wall the drone was given only the lean it had learnt
against the wind, and nothing to stop the 0.5 to 0.8 m/s it was moving at. That lean was a
little wrong, because the drone had been flying a pass and not standing still, so it went faster and
faster: 35 to 56 m along the wall in 20 s. Two causes:

- *Nothing braked.* The IMU still says how the speed changes, and the last good speed is known, so
  for some seconds the speed along the wall is known too. The hover now brakes on it
  (`InertialVelocity`, `RangeHover::alongWall`: 1.5 m/s^2 at most). It is worth seconds, not
  minutes: the IMU's own error makes it drift slowly afterwards.
- *The camera was not trusted again.* The position came back after 5 s, and the runaway check
  (`SH_WD_VIO_DV`) compared the camera's speed before and after the freeze with what the IMU felt
  in between, took the jump for a camera running away and cut it out of EKF2 for the rest of the
  flight. A position that has stopped moving says nothing about speed, so those samples are now
  left out.

**It gave up on one reading.** On `field_dust_silence` the camera goes silent in a dust cloud, so
the range hover starts on a rangefinder the dust spoils. On one of the eight flights the newest
reading at that instant was a short return off the dust. The spike gate threw it out, as it should,
and the start then had no wall and gave the drone to PX4's Altitude mode, which does not know the
wall is there: 0.24 m from it. Once running, the same hover waits half a second for the next good
reading; now its start does too.

**It shook in dust, and believed the camera too early.** With those two fixed, the same test still
came within 0.40 m of the wall on 2 of 8 flights (0.29 and 0.36 m). Two causes, one after the
other:

- *The shaking.* The hover worked out how fast the wall was coming closer from the difference
  between two readings. Dust puts 5 cm of noise on each, loses two in ten and shortens one in ten,
  and the rangefinder sits 24 cm below the drone's centre in Gazebo (`docs/gazebo_check.md`), so
  every tilt moves the reading as well. The hover answered all of that and shook the drone at 0.3
  to 0.8 m/s. The speed now comes from the rangefinder and the IMU together: the IMU carries it from
  one reading to the next, each reading corrects it a little, and no single reading counts for more
  than 10 cm. Replayed on the 14 recorded flights, its error falls from 0.50 to 0.19 m/s.
- *The early hand-back.* The camera came back in the same dust, and one second later the hover gave
  the drone to PX4's position hold. EKF2's position was good again but its speed was not yet, after
  8 s of flying without a fix, and PX4 swung the drone a metre either way on it. The hover now goes
  on until EKF2's speed toward the wall has agreed with the rangefinder's, within 0.3 m/s, for two
  seconds.

**It flew blind toward the wall.** With all of that in, one flight of the same test still went into
the wall, and this time before any hand-back. The dust had left the drone's own speed estimate
about 0.3 m/s wrong when the camera went silent. EKF2 then flies on the IMU alone and calls its
position good for another 4.5 s, so v24 held a wrong speed at zero and carried the drone from
0.8 to 0.3 m from the wall, where it touched. The rangefinder read every step of that correctly;
the wall guard moved the hold point back, but the policy was following the wrong speed. The
watchdog now ends that: no position fix for a second, and the wall measured more than 10 cm inside
`SH_WALL_MIN` on three readings in a row, hands back at once to the hover that holds the distance
on the rangefinder (`BlindClose`, trip 11, `blind_close`). A shorter loss, a gust that takes the
drone a few centimetres inside, and short readings off dust do not trip it: played back over the
logs of 32 fault flights flown without it, it fires in one, the flight that hit the wall, 2.7 s
after the camera went silent.

**It refused the wall after a short reading.** Flying these fixes through the older faults found one
more. A camera that runs away in dust (`field_runaway`, `docs/field-faults.md` "Heavy dust") leaves
the hover on a dusty rangefinder for the rest of the flight, and in 3 of 8 flights it gave that up
within seconds, with the wall read correctly all the while; one of them coasted into the wall in
Altitude mode. A return a little short (0.57 m, the wall at 0.90) had passed the spike gate, the next
readings were lost, and the one after was "longer after a gap", which is how the hover knows a beam
that goes through glass, so it was not used. The hover knows the distance it keeps: a reading that
agrees with that within the gate is now the wall, whatever the last one was. A longer one still
is not. The same flights showed that the new brake along the wall must stay off once a camera has
run away; that is in `docs/field-faults.md`.
