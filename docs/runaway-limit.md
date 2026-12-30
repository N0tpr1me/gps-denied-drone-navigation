# A stricter limit for a camera that runs away (`SH_WD_VIO_DV`)

2026-12-30, asked for by Zain. The question came out of the random flights (`docs/surprises.md`): the one
time v24 touched the wall, the camera's (VIO's) speed ran away along the wall at 0.39 m/s^2. The check
for that trips at 0.8 m/s of disagreement between the camera and the IMU over 3 s, and the disagreement
stopped at 0.80. Would a stricter limit catch it, and how many false alarms would it cost?

This is a test only. The default stays 0.8 m/s and the signed safety manual (1.18) is not touched. A new
default is Zain's decision, and a new version of the manual to sign.

## What counts, written before the first run

A **false alarm** is a trip on a flight where nothing makes the camera's speed run away. In simulation the
truth is known, so next to each one stands how much the camera's real speed error changed in the same
3 s: an alarm on a camera that really was that wrong is early, not false.

One flight is judged at every limit at once: the check only listens until it trips, so a log flown at
0.8 says what 0.6 would have done up to its first trip (`python -m eval.vio_runaway replay <ulog> 0.8 0.6`).
What happens after a trip has to be flown, with the limit set as a parameter.

A limit is worth offering to Zain if it meets all of these:

1. **No false alarm in Gazebo**: none on healthy holds (4 and 12 m/s of wind), on the field faults without a
   runaway, on the recorded camera errors in clear air and in a dust cloud, with GPS on, on a pass and
   on a 10-minute hold.
2. **Few in the fast simulator**: none on healthy or stressed flights in at least 15 flight hours a set, and
   fewer than one in 10 flight hours in dust.
3. **It catches what 0.8 misses**: a runaway of 0.3 m/s^2 in dust on at least 7 of 8 Gazebo seeds, and 0.4 on
   8 of 8.
4. **It helps**: flown at the limit, slow runaways touch the wall no more often than at 0.8, and slide less far along
   it (the median of the same eight seeds).
5. **The random faults again** (`field_random_*`, seeds 1 to 16): no more than the one touch v24 had, and no alarm on a
   seed that has no runaway.

Told beside them, because partners set the limit by it: the safety manual asks for a limit at least twice
the largest disagreement on healthy logs. The largest known so far is 0.36 m/s, so by that rule nothing under
0.72 is allowed on these flights either.

If no limit meets them, the answer is to leave 0.8 alone and say what would be needed instead.
