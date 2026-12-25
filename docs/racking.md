# Along warehouse racking

Counting stock along racks is the main indoor job for a camera drone, and it is the one place where
the forward rangefinder does not see a wall. It sees a box, a gap, a box pushed back by a hand's
width, an empty slot, and through an empty bay the next aisle. v24 steers by that sensor. It was
flown against glass while holding still (`docs/wall-range.md`), never against gaps while moving.
This page does that, in the mock and in Gazebo.

## The rack

One pattern of three bays, 8.25 m, in `envs/structure_hold/config.py` (`RACK_FACE`):

| What the beam meets | How far behind the rack's front |
| --- | --- |
| Uprights, every 2.75 m, 10 cm wide | 0 |
| Boxes, 80 cm wide | 0 to 30 cm: no two pallets are pushed in equally far |
| Gaps between pallets (3 to 10 cm) and an empty slot (88 cm) | 1.3 m, the back of the rack's other half |
| An empty bay (1.2 m of it) | 3.5 m, into the next aisle |

- **Gazebo:** the world `racking.sdf` is drawn from the pattern (`sim2real/gazebo/racking.py`), solid
  boxes and all, and the bridge's rangefinder reads the same pattern; a test follows the beam along
  the whole rack and holds the two together (`sim2real/gazebo/tests/test_racking.py`).
- **Mock:** `range.rack_prob` puts an episode in front of the rack, each somewhere else along it.

The wall of the hold, the distance it is scored on and a touch are all the rack's **front**, the
plane of the uprights. A drone that followed the beam into an empty slot would therefore count as
having hit the rack, as it would have.

**Not modelled:** shelf beams, pallets that hang out over the aisle, anything that changes with
height (the pattern is the same from the floor up), a rangefinder's cone (the beam is a line), and
what shiny wrap does to it. The camera tracking is the standard one; real aisles look alike, and
that may fool it more than anything here.

## What is flown

Gazebo, v24 with its forward rangefinder against tuned PX4, eight seeds each: 48 flights, 1 m off
the rack, a 2 m/s draught along the aisle with two gusts of 1 to 2 m/s.

| Scenario | What it is |
| --- | --- |
| `rack_pass` | The 5 m pass over boxes, gaps, an empty slot and uprights, ending with the beam through the empty bay |
| `rack_pass_from_gap` | The same pass, engaged while the beam looks into an empty slot: the first distance the module learns is 1.3 m too long |
| `rack_hold_edge` | A 60 s hold with the beam on the edge between an empty slot and a box: a few centimetres sideways change the reading by 1.2 m |

```
python -m eval.baselines.run_baseline --runner hold --label rack_v24 --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios rack_pass rack_pass_from_gap \
    rack_hold_edge -- --profile vio_at_engage --rangefinder
python -m eval.baselines.run_baseline --label rack_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios rack_pass rack_pass_from_gap \
    -- --profile vio_at_engage
python -m eval.baselines.run_baseline --label rack_edge_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios rack_hold_edge -- --profile vio_at_hover
```

The mock's config is `eval/configs/racking.yaml`: the pass and the hold, off the rack and off a flat
wall, v24, v22 (no rangefinder) and the PD.

## Pass mark, written before the first flight

1. v24 touches the rack in none of its 24 flights (the drone's centre within 0.40 m of the front).
2. It never comes closer to the front than 0.6 m: a gap must not pull it in.
3. On both passes it strays less from its distance to the rack than tuned PX4 (`wall_p95_m`, mean of
   eight seeds) and finishes every pass (at least 4.5 of the 5 m); on the hold its p95 on the true
   position is lower than tuned PX4's.
4. In the mock v24's p95 off the rack is at most 0.05 m worse than off the flat wall, for the pass
   and for the hold, and it hits the rack in no episode.

## Results

Not flown yet.
