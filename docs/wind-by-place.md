# Wind that changes from place to place

Until December 2026 the wind in both simulators was the same everywhere along a wall: only the
distance to the wall changed it. A drone flying a pass meets something else. Past a building's
corner or in front of a passage the wind is faster, comes from another side and arrives within a
second or two of flying. And a US bridge study found one drone "very unstable" between two bridges
side by side in a 16 mph wind (about 7 m/s), from the gusts going up and down; it could not work
there. That speed is inside the 8 m/s we say we hold in. This page flies those three places.

## What was added to the wind model

`envs/disturbance` takes an optional list of **zones** along the first surface
(`DisturbanceConfig.zones`, a scenario's `disturbance: {zones: [...]}`). A zone is a stretch from
`from_m` to `to_m`, metres along the wall with + to the right of someone facing it, with soft ends
`edge_m` wide. Inside it:

- `open`: the share of the wall's shelter that is gone (1: none left),
- `gain`: how much faster the wind is, gusts and turbulence with it,
- `along`: extra wind along the wall, as a share of the free wind's speed.

Nothing is drawn at random and a config without zones flies exactly the air it flew before
(`envs/disturbance/tests/test_zones.py`). The Gazebo plugin has the same terms, and the parity test
holds its C++ to the Python (`sim2real/gazebo/tests/test_parity.py`).

**How strong, and where the numbers come from.** The air in both jets moves at 1.5 times the free
wind. That is the top of what Li, Luo, Sandberg and Liu computed for a passage between two
non-parallel buildings, checked against wind tunnel measurements ([Revisiting the "Venturi effect"
in passage ventilation between two non-parallel buildings](https://core.ac.uk/download/42152912.pdf),
Building and Environment 2015: up to 1.49 times the undisturbed wind on the centre line at 2 m
height, less for most wind directions, and higher still at the upstream outer corners in some,
without a number for those). The 37 degree turn round the corner, the width of the soft edges and
the strength of the gusts between the bridges are our assumptions, not measurements.

**Not modelled:** wind that changes up the wall, the sideways pull of a jet's edge on the airframe
(the model pushes the drone at one point), and real airflow round a real building. Full airflow
modelling stays parked.

## What is flown

Gazebo, v24 with its forward rangefinder against tuned PX4, eight seeds each: 48 flights.

| Scenario | What it is |
| --- | --- |
| `wall1m_pass_corner_8ms` | The 5 m pass at 1 m off the wall in 8 m/s blowing into it. The last 1.5 m are past the corner: no shelter, and 12 m/s turned 37 degrees along the wall. The drone stops and holds there for 16 s |
| `wall1m_pass_gap_8ms` | The same pass; the middle 2 m cross a jet of 12 m/s into the wall. The wall stays whole for the rangefinder, so this is the wind alone (a beam that goes through a gap is `docs/racking.md`) |
| `bridge_gap_7ms` | A 60 s hold 1 m off the side of a bridge, in the wake of another one upwind, 7 m/s. Up and down gusts as strong as the level ones, plus the upwind deck's vortices: 2.1 m/s rms and up to 5.6 m/s up or down |

Stock PX4 flies the passes in Offboard from the companion script of `docs/surface-passes.md`, on
the same estimate.

```
python -m eval.baselines.run_baseline --runner hold --label place_v24 --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_pass_corner_8ms \
    wall1m_pass_gap_8ms bridge_gap_7ms -- --profile vio_at_engage --rangefinder
python -m eval.baselines.run_baseline --label place_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios wall1m_pass_corner_8ms \
    wall1m_pass_gap_8ms -- --profile vio_at_engage
python -m eval.baselines.run_baseline --label bridges_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios bridge_gap_7ms -- --profile vio_at_hover
```

The mock flies the same three places in `eval/configs/wind_by_place.yaml`, v24 and v22 against the
PD.

## Pass mark, written before the first flight

1. v24 touches the wall in none of its 24 flights (the drone's centre within 0.40 m of it).
2. On both passes v24 strays less from its distance to the wall than tuned PX4 (`wall_p95_m`, mean
   of eight seeds), and finishes every pass (at least 4.5 of the 5 m).
3. In the corner jet and in the gap v24's `wall_p95_m` is at most 0.15 m worse than on the same pass
   in even wind (0.07 to 0.08 m, `docs/surface-passes.md`).
4. Between the bridges v24 holds tighter than tuned PX4 (p95 on the true position, mean of eight)
   and stays in Structure Hold for all 60 s of every flight.

## Results

Flown 2026-12-25 and 26 in the cloud: v24 on the module of `docs/combined-faults.md` (`5ca859f`), 48
flights with tuned PX4's. Ten flights that a busy machine had starved were flown again, ours and tuned
PX4's alike (`docs/metrics.md`). Mean over eight seeds, worst seed in brackets.

| Place | Controller | Distance to the wall, p95 | From the moving hold point, p95 | Along the wall, p95 | Closest | Touches, crashes |
| --- | --- | --- | --- | --- | --- | --- |
| Past a corner, 12 m/s | v24 | **0.160 m** (0.33) | 0.377 m (0.50) | 0.28 m | 0.72 m | 0 |
| | tuned PX4 | 0.422 m (0.96) | 0.375 m (0.89) | **0.24 m** | 0.64 m | 0 |
| Through a jet in a gap, 12 m/s | v24 | **0.147 m** (0.19) | **0.227 m** (0.30) | 0.15 m | 0.68 m | 0 |
| | tuned PX4 | 0.420 m (0.84) | 0.333 m (0.83) | 0.17 m | 0.53 m | 0 |
| Between two bridges, 7 m/s | v24 | | **0.183 m** (0.34) | | 0.88 m | 0 |
| | tuned PX4 | | 0.348 m (0.74) | | 0.53 m | 0 |

**All four marks are met.** No touch in 24 flights and all 16 passes flown to the end; v24's distance to the
wall is off by about a third of tuned PX4's in both jets and 0.08 to 0.10 m more than in even wind (0.065 m
at 8 m/s, `docs/combined-faults.md`); and between the bridges it is 47 % tighter and stays in Structure
Hold on every flight.

- **Between two bridges is no special place for v24.** 0.18 m is what it holds beside a plain wall. The
  study's drone could not work there; what it flew on, and how it was tuned, we do not know, and our
  gusts are a model of that wake, not a recording of it.
- **Past the corner v24 is not better along the wall.** The jet blows at 12 m/s with 7 of them along
  the wall, and v24 gives way to that a little more than tuned PX4 does: 0.28 against 0.24 m, so
  that measured from the moving hold point the two are level. It has no memory that adds up a
  steady push from the side; toward the wall the rangefinder makes up for it.
- **The closest v24 came is 0.68 m**, in the gap, just inside the wall guard's 0.70 m, which stops the hold
  point and not the gust. Tuned PX4 came to 0.53 m there.

**The mock** (`eval/configs/wind_by_place.yaml`, 768 held-out episodes per cell, run 2026-12-26) flies the same
three places over many more draws of gusts and estimate error than Gazebo can. p95 on the true position, then the
share that hit the wall:

| | v24 | v22, no rangefinder | PD |
| --- | --- | --- | --- |
| Pass, even 8 m/s | **0.144 m**, 0 % | 0.169 m, 0 % | 0.351 m, 2.9 % |
| Pass past the corner | **0.306 m**, 0.3 % | 0.382 m, 2.1 % | 0.689 m, 26 % |
| Pass across the gap | **0.206 m**, 0.1 % | 0.256 m, 0.7 % | 0.591 m, 38 % |
| Hold between two bridges | **0.134 m**, 0 % | 0.166 m, 0 % | 0.345 m, 3.6 % |

It agrees with Gazebo on the order and on the bridges being an ordinary place, and it shows what eight seeds
cannot: past a corner v24 is not quite safe. Two of 768 passes ended on the wall there and one of 768 in the gap,
where even wind had none. Without the rangefinder it is seven times as many. **A pass past a corner or a gap in
8 m/s of wind needs the forward rangefinder**, and 1 m is close for it.

The safety manual's limit is a mean wind of 8 m/s (`docs/safety-manual.md` section 2). It has to be read where the
drone will be: with the half as much again of these scenarios, a free wind of a little over 5 m/s already
gives 8 at a corner. These flights at 12 m/s are outside the envelope, on purpose. The manual does not say so in those
words yet; that line is for its next version.
