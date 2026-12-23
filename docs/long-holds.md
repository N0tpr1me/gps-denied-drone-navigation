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
